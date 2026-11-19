/*
 * 文件名称：app_soc.c
 *
 * 数据流：
 *   上电 -> NVM记录或有效电压建立初值
 *        -> CurrentTask周期提交INA226电流和时间戳
 *        -> 梯形积分更新剩余电量
 *        -> CAN/CLI读取快照，低优先级路径按需保存。
 *
 * 并发约定：
 * CurrentTask是正常运行阶段唯一的积分写入者；其他任务只能通过本文件
 * 提供的接口复制快照。临界区只保护短小的RAM状态更新或结构体复制，
 * 其中不进行I2C、SPI、串口等慢速外设操作。
 */
#include "app_soc.h"

#include <string.h>

#ifndef SOC_HOST_TEST
#include "FreeRTOS.h"
#include "task.h"
/* 板端用FreeRTOS临界区保证复合快照不会被读到一半新、一半旧。 */
#define SOC_ENTER_CRITICAL() taskENTER_CRITICAL()
#define SOC_EXIT_CRITICAL()  taskEXIT_CRITICAL()
#else
/* 主机单元测试为单线程执行，不依赖FreeRTOS。 */
#define SOC_ENTER_CRITICAL() ((void)0)
#define SOC_EXIT_CRITICAL()  ((void)0)
#endif

/* 两次自动保存至少间隔60秒，限制Flash擦写频率。 */
#define SOC_SAVE_MIN_INTERVAL_MS  ((uint32_t)60000UL)
/* SOC已变化但始终不足1%时，最长10分钟也要保存一次。 */
#define SOC_SAVE_MAX_INTERVAL_MS  ((uint32_t)600000UL)
/* 100个百分之一百分点等于1.00%，作为常规保存变化门限。 */
#define SOC_SAVE_DELTA_CENTI      ((uint16_t)100U)

static SocSnapshot_t g_soc_snapshot;       /* 当前对外发布的完整SOC运行状态。 */
static int32_t g_previous_current_uA;       /* 上一个经死区处理的电流，供梯形积分使用。 */
static uint32_t g_previous_timestamp_ms;    /* 上一个电流样本的毫秒时间戳。 */
static uint8_t g_previous_sample_valid;     /* 1=已经有前一样本，可以计算两个点之间的面积。 */
static uint8_t g_has_persisted_state;       /* 1=本次运行中已有成功写入Flash的基准状态。 */
static uint16_t g_last_persisted_soc_centi; /* 最近成功保存的SOC，单位0.01%。 */
static uint32_t g_last_persisted_time_ms;   /* 最近成功保存发生的系统时间。 */
static uint32_t g_soh_full_start_ms;        /* 满充候选条件起始时间。 */
static uint32_t g_soh_empty_start_ms;       /* 3.00V结束候选起始时间。 */
static uint8_t g_soh_full_timing;           /* 1=正在确认满充条件。 */
static uint8_t g_soh_empty_timing;          /* 1=正在确认3.00V结束条件。 */

/* 诊断计数到UINT32_MAX后保持最大值，避免回绕成0造成误判。 */
static uint32_t Soc_IncrementSaturated(uint32_t value)
{
    if (value < 0xFFFFFFFFUL)
    {
        value++;
    }
    return value;
}

static uint16_t Soc_CalculateCentiPercent(int64_t remaining_uAs)
{
    int64_t scaled;

    /* 对边界值先钳位，既避免负SOC，也避免显示超过100%。 */
    if (remaining_uAs <= 0LL)
    {
        return 0U;
    }
    if (remaining_uAs >= SOC_FULL_CHARGE_UAS)
    {
        return 10000U;
    }

    /* 乘10000转换为0.01%；加除数一半实现整数四舍五入。 */
    scaled = remaining_uAs * 10000LL;
    scaled += SOC_FULL_CHARGE_UAS / 2LL;
    return (uint16_t)(scaled / SOC_FULL_CHARGE_UAS);
}

static uint16_t Soc_CalculateSohCenti(uint32_t capacity_uAh)
{
    uint64_t scaled;

    if (capacity_uAh >= SOC_RATED_CAPACITY_UAH)
    {
        return 10000U;
    }

    scaled = (uint64_t)capacity_uAh * 10000ULL;
    return (uint16_t)(scaled / (uint64_t)SOC_RATED_CAPACITY_UAH);
}

static void Soc_UpdateSoh(uint16_t cell_mv,
                          uint8_t voltage_valid,
                          uint32_t timestamp_ms,
                          int64_t delta_uAs,
                          uint8_t delta_valid)
{
    uint32_t elapsed_ms;

    if (g_soc_snapshot.soh_state == (uint8_t)SOH_STATE_WAIT_FULL)
    {
        /*
         * 当前充电模块在充满后直接停止内部充电，但INA226所在支路
         * 仍可能长期显示约-170mA，不能用小电流作为满充必要条件。
         * 因此本板级版本只使用持续高电压确认满充端点。
         */
        if ((voltage_valid != 0U) &&
            (cell_mv >= SOH_FULL_VOLTAGE_MV))
        {
            if (g_soh_full_timing == 0U)
            {
                g_soh_full_timing = 1U;
                g_soh_full_start_ms = timestamp_ms;
                g_soc_snapshot.soh_full_condition_ms = 0U;
            }
            else
            {
                elapsed_ms = timestamp_ms - g_soh_full_start_ms;
                g_soc_snapshot.soh_full_condition_ms = elapsed_ms;
                if (elapsed_ms >= SOH_FULL_CONFIRM_MS)
                {
                    /*
                     * 满充端点同时作为SOC的100%校准点，修正断电充电
                     * 或历史积分误差造成的SOC偏低，并请求掉电保存。
                     */
                    g_soc_snapshot.remaining_uAs = SOC_FULL_CHARGE_UAS;
                    g_soc_snapshot.soc_centi_percent = 10000U;
                    g_soc_snapshot.save_pending = 1U;
                    g_soc_snapshot.soh_state =
                        (uint8_t)SOH_STATE_LEARNING;
                    g_soc_snapshot.soh_learning_uAs = 0LL;
                    g_soc_snapshot.soh_full_condition_ms = 0U;
                    g_soh_full_timing = 0U;
                    g_soh_empty_timing = 0U;
                }
            }
        }
        else
        {
            g_soh_full_timing = 0U;
            g_soc_snapshot.soh_full_condition_ms = 0U;
        }
        return;
    }

    if ((delta_valid != 0U) && (delta_uAs > 0LL))
    {
        g_soc_snapshot.soh_learning_uAs += delta_uAs;
    }

    if ((voltage_valid != 0U) &&
        (cell_mv <= SOH_EMPTY_VOLTAGE_MV))
    {
        if (g_soh_empty_timing == 0U)
        {
            g_soh_empty_timing = 1U;
            g_soh_empty_start_ms = timestamp_ms;
        }
        else if ((uint32_t)(timestamp_ms - g_soh_empty_start_ms) >=
                 SOH_EMPTY_CONFIRM_MS)
        {
            g_soc_snapshot.soh_capacity_uAh =
                (uint32_t)(g_soc_snapshot.soh_learning_uAs / 3600LL);
            g_soc_snapshot.soh_centi_percent =
                Soc_CalculateSohCenti(g_soc_snapshot.soh_capacity_uAh);
            g_soc_snapshot.soh_valid = 1U;
            g_soc_snapshot.soh_state = (uint8_t)SOH_STATE_WAIT_FULL;
            g_soc_snapshot.soh_learning_uAs = 0LL;
            g_soc_snapshot.save_pending = 1U;
            g_soh_empty_timing = 0U;
        }
    }
    else
    {
        g_soh_empty_timing = 0U;
    }
}

/* 把INA226零点附近的小偏移清零，避免静置时SOC仍缓慢漂移。 */
static int32_t Soc_ApplyDeadband(int32_t current_uA)
{
    if ((current_uA > -SOC_CURRENT_DEADBAND_UA) &&
        (current_uA < SOC_CURRENT_DEADBAND_UA))
    {
        return 0L;
    }
    return current_uA;
}

static void Soc_EvaluateSaveRequest(uint32_t now_ms)
{
    uint16_t difference;  /* 当前SOC与最近保存SOC的绝对差，单位0.01%。 */
    uint32_t elapsed_ms;  /* 距离最近一次成功保存的时间。 */

    /* 没有初值时没有可保存的SOC。 */
    if (g_soc_snapshot.valid == 0U)
    {
        return;
    }

    if (g_has_persisted_state == 0U)
    {
        g_soc_snapshot.save_pending = 1U;
        return;
    }

    /* 不使用有符号减法，分别处理升高和降低，得到绝对变化量。 */
    if (g_soc_snapshot.soc_centi_percent >=
        g_last_persisted_soc_centi)
    {
        difference = (uint16_t)(
            g_soc_snapshot.soc_centi_percent -
            g_last_persisted_soc_centi);
    }
    else
    {
        difference = (uint16_t)(
            g_last_persisted_soc_centi -
            g_soc_snapshot.soc_centi_percent);
    }

    /* uint32_t无符号相减允许系统毫秒计数自然回绕。 */
    elapsed_ms = now_ms - g_last_persisted_time_ms;

    /*
     * 满足以下任一条件就置位请求：
     * 1. SOC变化至少1%，并且距离上次保存至少60秒；
     * 2. SOC虽只发生小变化，但已持续10分钟没有保存。
     * 这里只置标志，真正的Flash写入在低优先级存储路径执行。
     */
    if (((difference >= SOC_SAVE_DELTA_CENTI) &&
         (elapsed_ms >= SOC_SAVE_MIN_INTERVAL_MS)) ||
        ((difference > 0U) &&
         (elapsed_ms >= SOC_SAVE_MAX_INTERVAL_MS)))
    {
        g_soc_snapshot.save_pending = 1U;
    }
}

void Soc_InitEmpty(void)
{
    SocSnapshot_t empty; /* 先在局部变量中构造，缩短临界区时间。 */

    /* 清除有效位、序号、积分历史和所有诊断计数。 */
    (void)memset(&empty, 0, sizeof(empty));

    SOC_ENTER_CRITICAL();
    /* 一次性替换公开快照，其他任务不会看到初始化到一半的结构体。 */
    g_soc_snapshot = empty;
    /* 当前版本额定容量固定使用编译配置的2000mAh。 */
    g_soc_snapshot.rated_capacity_uAh =
        SOC_RATED_CAPACITY_UAH;
    g_previous_current_uA = 0L;
    g_previous_timestamp_ms = 0U;
    g_previous_sample_valid = 0U;
    g_has_persisted_state = 0U;
    g_last_persisted_soc_centi = 0U;
    g_last_persisted_time_ms = 0U;
    g_soh_full_start_ms = 0U;
    g_soh_empty_start_ms = 0U;
    g_soh_full_timing = 0U;
    g_soh_empty_timing = 0U;
    SOC_EXIT_CRITICAL();
}

void Soc_InitFromStored(const SocPersistentState_t *stored,
                        uint32_t now_ms)
{
    int64_t remaining_uAs; /* 经边界检查后真正用于恢复的剩余电量。 */

    /* 防御空指针：没有有效记录时回到“等待电压初值”的状态。 */
    if (stored == 0)
    {
        Soc_InitEmpty();
        return;
    }

    /*
     * 即使记录已通过CRC，也再次做物理范围钳位，避免异常值让SOC越界。
     * 当前算法使用编译期额定容量，不采用记录中的rated_capacity_uAh。
     */
    remaining_uAs = stored->remaining_uAs;
    if (remaining_uAs < 0LL)
    {
        remaining_uAs = 0LL;
    }
    else if (remaining_uAs > SOC_FULL_CHARGE_UAS)
    {
        remaining_uAs = SOC_FULL_CHARGE_UAS;
    }

    /* 先清除上一轮运行历史，再建立一份完整的NVM恢复快照。 */
    Soc_InitEmpty();

    SOC_ENTER_CRITICAL();
    /* 序号从1开始，0专门表示“从未发布有效SOC”。 */
    g_soc_snapshot.sequence = 1U;
    g_soc_snapshot.timestamp_ms = now_ms;
    g_soc_snapshot.remaining_uAs = remaining_uAs;
    g_soc_snapshot.soc_centi_percent =
        Soc_CalculateCentiPercent(remaining_uAs);
    g_soc_snapshot.valid = 1U;
    g_soc_snapshot.init_source = SOC_INIT_SOURCE_NVM;
    g_soc_snapshot.save_pending = 0U;
    g_soc_snapshot.soh_capacity_uAh =
        (stored->soh_valid == 1U) ? stored->learned_capacity_uAh : 0U;
    g_soc_snapshot.soh_centi_percent =
        (stored->soh_valid == 1U) ?
        Soc_CalculateSohCenti(stored->learned_capacity_uAh) : 0U;
    g_soc_snapshot.soh_valid =
        (stored->soh_valid == 1U) ? 1U : 0U;
    /* 这份状态本身来自Flash，所以可作为后续保存策略的比较基准。 */
    g_has_persisted_state = 1U;
    g_last_persisted_soc_centi =
        g_soc_snapshot.soc_centi_percent;
    g_last_persisted_time_ms = now_ms;
    SOC_EXIT_CRITICAL();
}

uint8_t Soc_TryInitializeFromVoltage(uint16_t cell_mv,
                                     uint32_t now_ms)
{
    uint16_t soc_centi;    /* 由电压估出的SOC，单位0.01%。 */
    int64_t remaining_uAs; /* 根据估算SOC反算出的初始剩余电荷量。 */

    /* 已有NVM或电压初值时禁止重复初始化，以免覆盖库仑积分结果。 */
    SOC_ENTER_CRITICAL();
    if (g_soc_snapshot.valid != 0U)
    {
        SOC_EXIT_CRITICAL();
        return 0U;
    }
    SOC_EXIT_CRITICAL();

    /*
     * 简化的单节三元锂电压初值模型：
     * <=3.05V视为0%，>=4.15V视为100%，中间做线性插值。
     * 它只用于启动初值，运行后的变化由库仑积分决定；实际OCV-SOC
     * 并非严格线性，且受负载、温度和静置时间影响。
     */
    if (cell_mv <= 3050U)
    {
        soc_centi = 0U;
    }
    else if (cell_mv >= 4150U)
    {
        soc_centi = 10000U;
    }
    else
    {
        /* 电压跨度1100mV；加550相当于除法前四舍五入。 */
        soc_centi = (uint16_t)(
            (((uint32_t)cell_mv - 3050UL) * 10000UL + 550UL) /
            1100UL);
    }

    /* 由SOC比例反算剩余电荷量；加5000实现除以10000时四舍五入。 */
    remaining_uAs =
        (SOC_FULL_CHARGE_UAS * (int64_t)soc_centi + 5000LL) /
        10000LL;

    /*
     * 再次检查valid，防止第一次检查后、正式发布前另一路完成初始化。
     * 成功时在同一临界区发布所有字段，保证读者获得一致快照。
     */
    SOC_ENTER_CRITICAL();
    if (g_soc_snapshot.valid == 0U)
    {
        g_soc_snapshot.sequence = 1U;
        g_soc_snapshot.timestamp_ms = now_ms;
        g_soc_snapshot.remaining_uAs = remaining_uAs;
        g_soc_snapshot.soc_centi_percent = soc_centi;
        g_soc_snapshot.valid = 1U;
        g_soc_snapshot.init_source = SOC_INIT_SOURCE_VOLTAGE;
        /* 电压初值尚未写入Flash，因此立即请求持久化。 */
        g_soc_snapshot.save_pending = 1U;
        /* 第一个电流样本只建立积分起点，不能与初始化前的样本积分。 */
        g_previous_sample_valid = 0U;
        SOC_EXIT_CRITICAL();
        return 1U;
    }
    SOC_EXIT_CRITICAL();
    return 0U;
}

void Soc_UpdateCurrent(int32_t current_uA,
                       uint16_t cell_mv,
                       uint8_t voltage_valid,
                       uint32_t timestamp_ms)
{
    uint32_t delta_ms;             /* 本次与上次电流样本的间隔，单位ms。 */
    int32_t filtered_current_uA;    /* 经过2mA死区后的本次电流。 */
    int64_t average_current_uA;     /* 两个相邻样本的平均电流。 */
    int64_t delta_uAs;              /* 本时间段流出的电荷量，单位uA*s。 */
    int64_t remaining_uAs;          /* 完成本次积分后的候选剩余电量。 */

    /*
     * SOC没有初始化时不能积分。该快速判断依赖“正常运行只有CurrentTask
     * 写积分状态”的单写者约定；初始化在任务启动阶段完成。
     */
    if (g_soc_snapshot.valid == 0U)
    {
        return;
    }

    /* 清除INA226零点附近的小电流偏置。 */
    filtered_current_uA = Soc_ApplyDeadband(current_uA);

    /* 梯形积分至少需要前后两个点；第一点只保存为积分起点。 */
    if (g_previous_sample_valid == 0U)
    {
        SOC_ENTER_CRITICAL();
        Soc_UpdateSoh(cell_mv,
                      voltage_valid,
                      timestamp_ms,
                      0LL,
                      0U);
        SOC_EXIT_CRITICAL();
        g_previous_current_uA = filtered_current_uA;
        g_previous_timestamp_ms = timestamp_ms;
        g_previous_sample_valid = 1U;
        return;
    }

    /* 无符号相减兼容系统tick发生32位回绕。 */
    delta_ms = timestamp_ms - g_previous_timestamp_ms;

    /*
     * 相同时间戳没有可积分时间；间隔超过100ms说明中途数据缺失。
     * 此时不假设旧电流一直持续，只记录一次gap并从当前样本重新起步。
     */
    if ((delta_ms == 0U) ||
        (delta_ms > SOC_MAX_INTEGRATION_GAP_MS))
    {
        SOC_ENTER_CRITICAL();
        g_soc_snapshot.gap_count =
            Soc_IncrementSaturated(g_soc_snapshot.gap_count);
        g_soc_snapshot.timestamp_ms = timestamp_ms;
        g_soc_snapshot.sequence =
            Soc_IncrementSaturated(g_soc_snapshot.sequence);
        SOC_EXIT_CRITICAL();

        SOC_ENTER_CRITICAL();
        Soc_UpdateSoh(cell_mv,
                      voltage_valid,
                      timestamp_ms,
                      0LL,
                      0U);
        SOC_EXIT_CRITICAL();

        /* 当前点成为下一次积分的新起点。 */
        g_previous_current_uA = filtered_current_uA;
        g_previous_timestamp_ms = timestamp_ms;
        return;
    }

    /* 梯形法：用前后两个电流的平均值近似这段时间内的平均电流。 */
    average_current_uA =
        ((int64_t)g_previous_current_uA +
         (int64_t)filtered_current_uA) / 2LL;
    /* uA * ms / 1000 = uA*s；正数表示放出，负数表示充入。 */
    delta_uAs =
        (average_current_uA * (int64_t)delta_ms) / 1000LL;
    /* 正电流放电需要从剩余量中减去；负电流会使减法变成增加。 */
    remaining_uAs = g_soc_snapshot.remaining_uAs - delta_uAs;

    /* 把积分结果限制在0~额定满电量，禁止欠量或过充显示。 */
    if (remaining_uAs < 0LL)
    {
        remaining_uAs = 0LL;
    }
    else if (remaining_uAs > SOC_FULL_CHARGE_UAS)
    {
        remaining_uAs = SOC_FULL_CHARGE_UAS;
    }

    /* 在一个短临界区内同步更新电量、百分比、时间和诊断计数。 */
    SOC_ENTER_CRITICAL();
    /*
     * 先提交积分结果，再处理满充端点。这样本轮若完成60秒确认，
     * Soc_UpdateSoh()写入的100%不会被校准前的局部结果覆盖。
     */
    g_soc_snapshot.remaining_uAs = remaining_uAs;
    g_soc_snapshot.soc_centi_percent =
        Soc_CalculateCentiPercent(remaining_uAs);
    Soc_UpdateSoh(cell_mv,
                  voltage_valid,
                  timestamp_ms,
                  delta_uAs,
                  1U);
    g_soc_snapshot.timestamp_ms = timestamp_ms;
    g_soc_snapshot.integration_count =
        Soc_IncrementSaturated(g_soc_snapshot.integration_count);
    g_soc_snapshot.sequence =
        Soc_IncrementSaturated(g_soc_snapshot.sequence);
    /* 只计算并置位保存请求，不在临界区执行Flash操作。 */
    Soc_EvaluateSaveRequest(timestamp_ms);
    SOC_EXIT_CRITICAL();

    /* 当前样本成为下次梯形积分的左端点。 */
    g_previous_current_uA = filtered_current_uA;
    g_previous_timestamp_ms = timestamp_ms;
}

uint8_t Soc_GetSnapshot(SocSnapshot_t *snapshot)
{
    /* 调用者必须提供接收空间。 */
    if (snapshot == 0)
    {
        return 0U;
    }

    /* 有效性判断和整结构体复制处于同一临界区，保证快照一致。 */
    SOC_ENTER_CRITICAL();
    if (g_soc_snapshot.valid == 0U)
    {
        SOC_EXIT_CRITICAL();
        return 0U;
    }
    *snapshot = g_soc_snapshot;
    SOC_EXIT_CRITICAL();
    return 1U;
}

uint8_t Soc_GetSaveRequest(SocPersistentState_t *state)
{
    /* 调用者必须提供用于接收待保存副本的空间。 */
    if (state == 0)
    {
        return 0U;
    }

    /* 只有SOC有效且保存请求已置位时才产生持久化副本。 */
    SOC_ENTER_CRITICAL();
    if ((g_soc_snapshot.valid == 0U) ||
        (g_soc_snapshot.save_pending == 0U))
    {
        SOC_EXIT_CRITICAL();
        return 0U;
    }

    /*
     * 复制的是此刻完整的值，而不是地址。即使后续积分继续更新，
     * 存储模块仍会把这一次请求对应的同一份历史状态写入Flash。
     */
    state->remaining_uAs = g_soc_snapshot.remaining_uAs;
    state->rated_capacity_uAh =
        g_soc_snapshot.rated_capacity_uAh;
    state->timestamp_ms = g_soc_snapshot.timestamp_ms;
    state->soc_centi_percent =
        g_soc_snapshot.soc_centi_percent;
    state->learned_capacity_uAh =
        g_soc_snapshot.soh_capacity_uAh;
    state->soh_valid = g_soc_snapshot.soh_valid;
    SOC_EXIT_CRITICAL();
    return 1U;
}

void Soc_MarkPersisted(const SocPersistentState_t *saved,
                       uint32_t now_ms)
{
    /* 写入失败时存储层不会调用本函数，因此请求会保留供后续重试。 */
    if (saved == 0)
    {
        return;
    }

    SOC_ENTER_CRITICAL();
    /* 基准必须使用真正写入成功的副本，而不是此刻可能已变化的最新SOC。 */
    g_has_persisted_state = 1U;
    g_last_persisted_soc_centi = saved->soc_centi_percent;
    g_last_persisted_time_ms = now_ms;
    g_soc_snapshot.save_pending = 0U;
    /*
     * Flash写入期间SOC可能继续变化，所以清除请求后立即重新评估。
     * 若变化已经再次满足门限，会重新置位save_pending，避免漏存。
     */
    Soc_EvaluateSaveRequest(now_ms);
    /*
     * Flash写入的可能是SOH学习完成前复制的旧状态。
     * 若当前SOH与刚写入的副本不同，必须保留新请求。
     */
    if ((g_soc_snapshot.soh_valid != saved->soh_valid) ||
        ((g_soc_snapshot.soh_valid != 0U) &&
         (g_soc_snapshot.soh_capacity_uAh !=
          saved->learned_capacity_uAh)))
    {
        g_soc_snapshot.save_pending = 1U;
    }
    SOC_EXIT_CRITICAL();
}
    /* 本次上电还没有任何成功保存记录，立即请求建立持久化基准。 */
