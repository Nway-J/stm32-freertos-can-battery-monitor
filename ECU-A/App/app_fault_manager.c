/*
 * 文件名称：app_fault_manager.c
 * 模块名称：统一故障生命周期管理器
 *
 * 一、这个模块解决什么问题
 * ------------------------------------------------------------
 * ADC只能给出“这一刻测到多少伏、多少摄氏度”。如果直接用一次采样结果
 * 决定故障，电气噪声或阈值附近的轻微波动就会导致故障反复出现和消失。
 *
 * 本模块把一次测量结果转换成具有时间确认、锁存和恢复规则的故障状态：
 *
 *   正常(CLEAR)
 *       ↓ 条件异常
 *   等待确认(PENDING)
 *       ↓ 异常连续达到confirm_ms
 *   已确认(CONFIRMED)
 *       ↓ 数值进入恢复范围
 *   等待恢复稳定(RECOVERY_PENDING)
 *       ↓ 稳定达到recovery_confirm_ms
 *   自动清除，或者等待人工按键后清除
 *
 * 二、文件内部的三层结构
 * ------------------------------------------------------------
 * 1. g_fault_config[]：保存每种故障不变的规则，例如确认时间和故障等级；
 * 2. FaultManager_UpdateCondition()：所有故障共用的一套生命周期状态机；
 * 3. FaultManager_UpdateSensor()：把电压、温度等物理量转换成0/1条件，
 *    再交给通用生命周期状态机处理。
 *
 * 三、本模块输出什么
 * ------------------------------------------------------------
 * active_mask：当前已经确认且尚未清除的全部故障；
 * latched_mask：需要人工清除的故障；
 * critical_mask：会要求BMS进入FAULT状态的关键故障；
 * recovery_ready_mask：恢复条件已经稳定、现在允许清除的故障；
 * newly_confirmed_mask：只在故障刚确认的这一轮出现，用于生成事件；
 * newly_cleared_mask：只在故障刚清除的这一轮出现，用于生成事件。
 *
 * 四、本模块不负责什么
 * ------------------------------------------------------------
 * 本模块不读取ADC寄存器，不控制蜂鸣器或LED，不发送CAN，也不写Flash。
 * BmsTask读取本模块的结果后，才决定状态切换、报警、CAN通知和日志记录。
 *
 * 五、在整个项目中的数据流
 * ------------------------------------------------------------
 * TIM3每1ms触发ADC和DMA
 *        ↓
 * SensorTask换算并发布SensorSample_t快照
 *        ↓
 * BmsTask每10ms调用FaultManager_UpdateSensor()
 *        ↓
 * 生成OV、UV、OT等故障的触发条件和恢复条件
 *        ↓
 * FaultManager_UpdateCondition()更新每种故障的生命周期
 *        ↓
 * FaultManager_EndEvaluation()生成各类汇总掩码
 *        ↓
 * BmsTask根据快照进入FAULT、通知CanTask或产生Flash日志事件
 *
 * 六、测试注入
 * ------------------------------------------------------------
 * CLI可以强制指定传感器类故障的“触发条件”为1，但不会修改真实ADC值和
 * SensorSample_t。这样可以验证完整故障流程，同时保留真实测量现场。
 */

#include "app_fault_manager.h"

#include "FreeRTOS.h"
#include "task.h"

/*
 * FaultConfig_t：一种故障的固定配置。
 *
 * 这些字段描述“规则”，运行过程中不会变化；某项故障当前处于什么状态，
 * 则保存在g_fault_manager.items[]中。
 *
 * 以过压为例：
 * mask=FAULT_MASK_OV          表示过压占故障码bit0；
 * confirm_ms=500              表示过压连续500ms才正式确认；
 * recovery_confirm_ms=1000    表示恢复条件连续1000ms才允许清除；
 * level=FAULT_LEVEL_CRITICAL  表示它会要求BMS进入FAULT；
 * manual_clear=1              表示恢复稳定后仍需要按恢复键。
 */
typedef struct
{
    // 该故障在16位总故障码中占用的位。
    uint16_t mask;
    // 触发条件必须连续成立多久才正式确认，单位ms；0表示立即确认。
    uint16_t confirm_ms;
    // 恢复条件必须连续成立多久才允许清除，单位ms。
    uint16_t recovery_confirm_ms;
    // WARNING只上报，CRITICAL要求状态机进入故障状态。
    FaultLevel_t level;
    // 1表示恢复稳定后仍需人工请求清除；0表示允许自动清除。
    uint8_t manual_clear;
} FaultConfig_t;

/*
 * 十种故障的配置表。
 *
 * 数组下标必须与FaultId_t枚举顺序严格一致：items[id]、配置[id]和故障名称
 * 都依靠同一个id对应。如果改变FaultId_t顺序，必须同时调整本表。
 *
 * confirm_ms为0的故障会在条件出现时立即确认，例如ADC超时和CAN Bus-Off；
 * WARNING故障只记录和上报，CRITICAL故障会参与BMS故障状态判断。
 * 当前阈值和时间用于毕业设计原型验证，不代表量产电池安全标定。
 */
static const FaultConfig_t g_fault_config[FAULT_ID_COUNT] =
{
    // 故障位               确认时间 恢复时间 等级                人工清除
    // 电池过压：连续异常500ms确认，恢复稳定后需要人工清除。
    {FAULT_MASK_OV,          500U, 1000U, FAULT_LEVEL_CRITICAL, 1U},
    // 电池欠压：连续异常500ms确认，恢复稳定后需要人工清除。
    {FAULT_MASK_UV,          500U, 1000U, FAULT_LEVEL_CRITICAL, 1U},
    // 电池过温：连续异常500ms确认，恢复稳定后需要人工清除。
    {FAULT_MASK_OT,          500U, 1000U, FAULT_LEVEL_CRITICAL, 1U},
    // NTC开路：Sensor分类结果持续500ms后确认。
    {FAULT_MASK_NTC_OPEN,    500U, 1000U, FAULT_LEVEL_CRITICAL, 1U},
    // NTC短路：Sensor分类结果持续500ms后确认。
    {FAULT_MASK_NTC_SHORT,   500U, 1000U, FAULT_LEVEL_CRITICAL, 1U},
    // 快照字段矛盾：比物理阈值故障更快确认，指出数据本身不可信。
    {FAULT_MASK_SENSOR_DATA, 100U, 1000U, FAULT_LEVEL_CRITICAL, 1U},
    // 100ms内没有新鲜快照：立即确认，防止继续使用过期测量值。
    {FAULT_MASK_ADC_TIMEOUT,   0U, 1000U, FAULT_LEVEL_CRITICAL, 1U},
    // 上电自检失败：立即确认，由BMS自检流程提供条件。
    {FAULT_MASK_SELF_CHECK,    0U, 1000U, FAULT_LEVEL_CRITICAL, 1U},
    // CAN错误率升高但未离线：先作为警告，恢复后自动清除。
    {FAULT_MASK_CAN_DEGRADED,500U, 1000U, FAULT_LEVEL_WARNING,  0U},
    // CAN控制器进入Bus-Off：立即确认，恢复稳定后仍需人工清除。
    {FAULT_MASK_CAN_BUS_OFF,   0U, 1000U, FAULT_LEVEL_CRITICAL, 1U}
};

/*
 * g_fault_manager保存十种故障的运行状态和本轮汇总结果。
 *
 * BmsTask是唯一写入者。static限制其他.c文件直接访问，其他任务必须调用
 * FaultManager_GetSnapshot()取得副本，避免外部代码绕过生命周期规则改状态。
 */
static FaultManagerSnapshot_t g_fault_manager;

/*
 * CLI故障注入掩码。
 *
 * 某一位为1时，只会在UpdateCondition()入口把该故障的trip_condition强制
 * 设为1，确认时间、锁存和恢复过程仍然照常执行。变量公开是为了Keil Watch
 * 观察，业务代码应通过Set/Get接口访问。
 */
volatile uint16_t g_fault_inject_mask = FAULT_MASK_NONE;

/*
 * 把一个FaultItem_t恢复到“没有故障”的初始状态。
 *
 * 清除状态和本轮计时，但故意保留occurrence_count，因为它统计的是本次上电
 * 期间该故障总共确认过多少次，而不是当前是否存在故障。
 */
static void FaultItem_SetClear(FaultItem_t *item)
{
    item->state = FAULT_STATE_CLEAR;
    item->state_since_ms = 0U;
    item->pending_ms = 0U;
    item->recovery_ms = 0U;
    item->recovery_ready = 0U;
}

/*
 * 正式确认一种故障。
 *
 * 调用时机有两种：confirm_ms为0时立即调用，或者PENDING持续时间达到要求
 * 后调用。除了把状态改成CONFIRMED，还会增加发生次数，并在
 * newly_confirmed_mask中置位。后者使BmsTask只生成一次日志，而不会在故障
 * 持续期间每10ms重复记录。
 */
static void FaultItem_Confirm(FaultId_t id,
                              FaultItem_t *item,
                              uint32_t now_ms)
{
    item->state = FAULT_STATE_CONFIRMED;
    item->state_since_ms = now_ms;
    item->pending_ms = g_fault_config[id].confirm_ms;
    item->recovery_ms = 0U;
    item->recovery_ready = 0U;

    // 使用饱和计数，防止长期运行后从0xFFFF回绕到0。
    if (item->occurrence_count < 0xFFFFU)
    {
        item->occurrence_count++;
    }

    g_fault_manager.newly_confirmed_mask |= g_fault_config[id].mask;
}

/*
 * 正式清除一种已确认故障。
 *
 * 清除前，调用者必须已经检查恢复时间和人工清除条件。本函数在
 * newly_cleared_mask中置位，使BmsTask能够保存一条“故障恢复”日志，随后
 * 再把该故障项恢复为CLEAR。
 */
static void FaultItem_ClearConfirmed(FaultId_t id,
                                     FaultItem_t *item)
{
    g_fault_manager.newly_cleared_mask |= g_fault_config[id].mask;
    FaultItem_SetClear(item);
}


/*
 * FaultManager_Init()：故障管理器上电初始化。
 *
 * 调用位置：main()创建FreeRTOS任务之前。
 * 作用：让每种故障都从CLEAR开始，清空计时、发生次数、汇总掩码和测试注入。
 * 该函数只在初始化阶段调用，正常10ms评估不能重复调用，否则会丢失故障。
 */
void FaultManager_Init(void)
{
    uint8_t i;

    // 每个故障项独立清零，避免不同故障共享计时状态。
    for (i = 0U; i < (uint8_t)FAULT_ID_COUNT; i++)
    {
        g_fault_manager.items[i].occurrence_count = 0U;
        FaultItem_SetClear(&g_fault_manager.items[i]);
    }

    g_fault_manager.active_mask = FAULT_MASK_NONE;
    g_fault_manager.latched_mask = FAULT_MASK_NONE;
    g_fault_manager.critical_mask = FAULT_MASK_NONE;
    g_fault_manager.recovery_ready_mask = FAULT_MASK_NONE;
    g_fault_manager.newly_confirmed_mask = FAULT_MASK_NONE;
    g_fault_manager.newly_cleared_mask = FAULT_MASK_NONE;
    g_fault_inject_mask = FAULT_MASK_NONE;
}

/*
 * 开始一轮故障评估。
 *
 * newly_confirmed_mask和newly_cleared_mask表示“这一轮刚发生的边沿”，只能
 * 保留一个BmsTask周期。因此每轮检查所有故障以前，必须先把这两个量清零。
 * active_mask等持续状态不会在这里清除，它们在EndEvaluation()中重新汇总。
 */
void FaultManager_BeginEvaluation(void)
{
    /*
     * 这两个掩码只表示“本轮新发生的边沿事件”，
     * 不能像active_mask一样跨周期保留。
     */
    g_fault_manager.newly_confirmed_mask = FAULT_MASK_NONE;
    g_fault_manager.newly_cleared_mask = FAULT_MASK_NONE;
}


/*
 * FaultManager_UpdateCondition()：通用的单故障生命周期状态机。
 *
 * 输入：
 * id                 要更新哪一种故障；
 * trip_condition     当前是否满足故障触发条件，1=异常；
 * recovery_condition 当前是否进入安全恢复范围，1=满足恢复条件；
 * now_ms             当前毫秒时间，用于计算条件持续时间。
 *
 * trip_condition和recovery_condition不是简单的逻辑取反。以过压为例：
 * 电压>4.20V时trip=1；电压<4.10V时recovery=1；4.10～4.20V时两者都是0。
 * 中间这段迟滞区可避免电压在阈值附近抖动时反复确认和恢复。
 *
 * 过压实际例子：
 * 0ms测得4.25V      CLEAR→PENDING，记录开始时间；
 * 300ms仍为4.25V    只更新pending_ms，尚未正式故障；
 * 500ms仍为4.25V    PENDING→CONFIRMED，并产生一次新确认位；
 * 后来降到4.05V     CONFIRMED→RECOVERY_PENDING；
 * 4.05V保持1000ms   recovery_ready=1，但人工故障仍保持活动；
 * 用户按恢复键      RequestManualClear()才把它清除。
 *
 * 输出没有使用返回值，而是更新g_fault_manager.items[id]以及新确认/新清除位。
 */
void FaultManager_UpdateCondition(FaultId_t id,
                                  uint8_t trip_condition,   //表示当前是否满足触发条件：1：当前异常；0：当前不满足触发条件
                                  uint8_t recovery_condition, //表示当前是否满足恢复条件
                                  uint32_t now_ms)
{
    FaultItem_t *item;
    const FaultConfig_t *config;
    uint32_t elapsed_ms;

    // 防止非法ID造成items[]和配置表越界。
    if ((uint32_t)id >= (uint32_t)FAULT_ID_COUNT)
    {
        return;
    }

    item = &g_fault_manager.items[id];
    config = &g_fault_config[id];

    /*
     * 注入命中当前故障时，强制触发条件为1、恢复条件为0。
     * 后面的生命周期仍照常执行确认时间、锁存和恢复流程。
     */
    if ((g_fault_inject_mask & config->mask) != 0U)
    {
        trip_condition = 1U;
        recovery_condition = 0U;
    }

    // 将调用者传入的任意非零值统一规范成1，后面只处理明确的0/1。
    trip_condition = (trip_condition != 0U) ? 1U : 0U;
    recovery_condition = (recovery_condition != 0U) ? 1U : 0U;

    switch (item->state)
    {
        /* 当前没有已确认故障，等待第一次异常出现。 */
        case FAULT_STATE_CLEAR:
            item->pending_ms = 0U;
            item->recovery_ms = 0U;
            item->recovery_ready = 0U;

            // 第一次发现异常：需要确认时间则进入PENDING，否则立即确认。
            if (trip_condition != 0U)
            {
                if (config->confirm_ms == 0U)
                {
                    FaultItem_Confirm(id, item, now_ms);
                }
                else
                {
                    item->state = FAULT_STATE_PENDING;
                    item->state_since_ms = now_ms;
                }
            }
            break;

        /* 异常已经出现，但还在等待确认时间，用来过滤瞬态干扰。 */
        case FAULT_STATE_PENDING:
            if (trip_condition == 0U)
            {
                /*
                 * 确认时间内条件消失，说明只是瞬态，
                 * 不计为一次已确认故障。
                 */
                FaultItem_SetClear(item);
            }
            else
            {
                /*
                 * 使用无符号减法计算持续时间。
                 * 即使32位Tick发生回绕，短时间间隔仍能得到正确差值。
                 */
                elapsed_ms = (uint32_t)(now_ms - item->state_since_ms);
                item->pending_ms = elapsed_ms;

                if (elapsed_ms >= config->confirm_ms)
                {
                    FaultItem_Confirm(id, item, now_ms);
                }
            }
            break;

        /* 故障已经生效；只有进入恢复范围后才开始计算恢复时间。 */
        case FAULT_STATE_CONFIRMED:
            item->pending_ms = config->confirm_ms;
            item->recovery_ms = 0U;
            item->recovery_ready = 0U;

            // 只有达到独立恢复阈值，才开始累计恢复稳定时间。
            if (recovery_condition != 0U)
            {
                item->state = FAULT_STATE_RECOVERY_PENDING;
                item->state_since_ms = now_ms;

                if (config->recovery_confirm_ms == 0U)
                {
                    item->recovery_ready = 1U;
                }
            }
            break;

        /* 数值已经进入恢复范围，正在确认这种恢复是否能够稳定保持。 */
        case FAULT_STATE_RECOVERY_PENDING:
            /*
             * 原故障重新出现，或者恢复条件失去，
             * 都必须回到CONFIRMED重新累计恢复时间。
             */
            if ((trip_condition != 0U) ||
                (recovery_condition == 0U))
            {
                item->state = FAULT_STATE_CONFIRMED;
                item->state_since_ms = now_ms;
                item->recovery_ms = 0U;
                item->recovery_ready = 0U;
            }
            else
            {
                elapsed_ms = (uint32_t)(now_ms - item->state_since_ms);
                item->recovery_ms = elapsed_ms;

                // 恢复时间达到要求后，人工故障只标记ready，不会自行清除。
                if (elapsed_ms >= config->recovery_confirm_ms)
                {
                    item->recovery_ready = 1U;

                    if (config->manual_clear == 0U)
                    {
                        FaultItem_ClearConfirmed(id, item);
                    }
                }
            }
            break;

        default:
            /*
             * 状态值被破坏时回到CLEAR。
             * 后续完整系统会同时报告FAULT_INTERNAL。
             */
            FaultItem_SetClear(item);
            break;
    }
}

/*
 * FaultManager_EndEvaluation()：把十个独立故障项汇总成对外故障码。
 *
 * items[]适合查看某一种故障的详细状态，但状态机、CAN和CLI需要快速知道
 * “目前有哪些故障”。因此本函数遍历全部故障，将对应位组合成四个掩码。
 *
 * 例如过压与过温可以同时存在，此时：
 * active_mask = FAULT_MASK_OV | FAULT_MASK_OT = 0x0001 | 0x0004 = 0x0005。
 *
 * 每轮都先清零再重新生成，保证已经清除的故障位不会残留。PENDING还不是
 * 正式故障，因此不会进入任何对外活动故障掩码。
 */

void FaultManager_EndEvaluation(void)
{
    uint8_t i;  //当前正在检查第几个故障
    uint16_t mask;  //当前故障对应的掩码
    FaultItem_t *item; //当前故障的运行状态
    const FaultConfig_t *config; //当前故障的固定配置

    /*
     * 汇总掩码每轮从items[]重新生成，而不是只置位不清位。
     * 这样故障清除后不会在总故障码中残留旧位。
     */
    g_fault_manager.active_mask = FAULT_MASK_NONE;
    g_fault_manager.latched_mask = FAULT_MASK_NONE;
    g_fault_manager.critical_mask = FAULT_MASK_NONE;
    g_fault_manager.recovery_ready_mask = FAULT_MASK_NONE;

    for (i = 0U; i < (uint8_t)FAULT_ID_COUNT; i++)
    {
        item = &g_fault_manager.items[i];
        config = &g_fault_config[i];
        mask = config->mask;

        // PENDING尚未确认，不对外报告为活动故障。
        if ((item->state == FAULT_STATE_CONFIRMED) ||
            (item->state == FAULT_STATE_RECOVERY_PENDING))
        {
            g_fault_manager.active_mask |= mask;

            if (config->manual_clear != 0U)
            {
                g_fault_manager.latched_mask |= mask;
            }

            if (config->level == FAULT_LEVEL_CRITICAL)
            {
                g_fault_manager.critical_mask |= mask;
            }

            if (item->recovery_ready != 0U)
            {
                g_fault_manager.recovery_ready_mask |= mask;
            }
        }
    }
}

/*
 * FaultManager_IsSampleConsistent()：检查一帧快照内部是否自洽。
 *
 * 它检查的是“数据结构是否可信”，不是检查电压或温度是否超过安全阈值。
 * 例如电压4.30V虽然会触发OV，但只要ADC和有效标志正确，它仍是一帧自洽
 * 数据，不应同时报告SENSOR_DATA。
 *
 * NTC被分类为开路或短路时，temperature_valid=0是预期关系；只有NTC分类
 * 正常却没有有效温度，或者原始ADC越界等矛盾情况，才判为不自洽。
 */
static uint8_t FaultManager_IsSampleConsistent(const SensorSample_t *sample)
{
    // 没有有效序号、ADC超出12位范围或电压换算无效，都属于不可信快照。
    if ((sample == 0) ||
        (sample->sequence == 0U) ||
        (sample->adc_pa0 > 4095U) ||
        (sample->adc_pa1 > 4095U) ||
        (sample->voltage_valid == 0U))
    {
        return 0U;
    }

    // NTC分类为正常时，必须同时存在有效温度结果。
    if (sample->ntc_input == NTC_INPUT_NORMAL)
    {
        return (sample->temperature_valid != 0U) ? 1U : 0U;
    }

    // NTC已分类为开路/短路时，温度无效是合理结果，不重复报告SENSOR_DATA。
    if ((sample->ntc_input == NTC_INPUT_OPEN_SUSPECT) ||
        (sample->ntc_input == NTC_INPUT_SHORT_SUSPECT))
    {
        return (sample->temperature_valid == 0U) ? 1U : 0U;
    }

    return 0U;
}

/*
 * FaultManager_UpdateSensor()：把一帧传感器快照转换成故障条件。
 *
 * 本函数是Sensor模块和通用故障状态机之间的适配层。执行顺序如下：
 *
 * SensorSample_t快照
 *      ↓ 是否存在且sequence有效
 * present
 *      ↓ 时间戳距现在是否小于100ms
 * fresh
 *      ↓ ADC、有效标志和NTC分类是否互相一致
 * consistent
 *      ↓ 生成每种故障的trip/recovery布尔条件
 * UpdateCondition()分别更新OV、UV、OT、NTC、数据异常和ADC超时
 *      ↓
 * EndEvaluation()生成汇总掩码
 *
 * 为什么要先判断数据可用性：如果ADC已经停止，最后一帧恰好为4.30V，不能
 * 永远拿这帧旧数据继续判断过压；此时应报告ADC_TIMEOUT。物理量不可用时，
 * OV、UV、OT既不继续确认，也不根据无效值执行恢复。
 *
 * 本函数只更新七种传感器相关故障。SELF_CHECK、CAN_DEGRADED和CAN_BUS_OFF
 * 的条件由BMS模块取得自检和CAN驱动状态后，再调用UpdateCondition()更新。
 * 最后BMS模块会再次调用EndEvaluation()，把十种故障统一汇总。
 */
void FaultManager_UpdateSensor(const SensorSample_t *sample,    //传感器快照地址
                               uint8_t sample_available,    //是否成功接收到一帧快照
                               uint32_t now_ms)
{
    /* 中间变量把“存在、新鲜、自洽、可用于物理判断”四层含义分开。 */
    uint8_t present;    //有没有一帧已发布的数据？
    uint8_t fresh;  //这帧数据是否新鲜？(年龄<100ms)
    uint8_t consistent; //快照中的字段是否互相符合逻辑？
    uint8_t voltage_usable; //电压是否可用于OV/UV判断？(新鲜且已换算)
    uint8_t temperature_usable; //温度是否可用于OT判断？(新鲜且已换算且NTC分类正常)

    // present只证明存在一帧带有效序号的快照。
    present = ((sample_available != 0U) &&
               (sample != 0) &&
               (sample->sequence != 0U)) ? 1U : 0U;

    // 快照年龄达到100ms即视为超时；时间差写法兼容Tick回绕。
    fresh = ((present != 0U) &&
             ((uint32_t)(now_ms - sample->timestamp_ms) < 100U)) ? 1U : 0U;

    // 只有新鲜快照才进行字段一致性判断，过期数据统一交给ADC_TIMEOUT处理。
    consistent = (fresh != 0U) ?
                 FaultManager_IsSampleConsistent(sample) : 0U;

    // OV和UV必须使用新鲜、已成功换算的电压。
    voltage_usable = ((fresh != 0U) &&
                      (sample->voltage_valid != 0U)) ? 1U : 0U;

    // OT必须使用新鲜、分类正常且已成功换算的温度。
    temperature_usable = ((fresh != 0U) &&
                          (sample->temperature_valid != 0U) &&
                          (sample->ntc_input == NTC_INPUT_NORMAL)) ? 1U : 0U;

    // 一帧快照对应一次完整评估周期。
    FaultManager_BeginEvaluation();

    FaultManager_UpdateCondition(
        FAULT_ID_OV,
        // 触发阈值4.20V，恢复阈值4.10V，中间0.10V形成迟滞区。
        (uint8_t)((voltage_usable != 0U) &&
                  (sample->cell_voltage_v > 4.20f)),
        (uint8_t)((voltage_usable != 0U) &&
                  (sample->cell_voltage_v < 4.10f)),
        now_ms);

    FaultManager_UpdateCondition(
        FAULT_ID_UV,
        // 触发阈值3.00V，恢复阈值3.10V，中间0.10V形成迟滞区。
        (uint8_t)((voltage_usable != 0U) &&
                  (sample->cell_voltage_v < 3.00f)),
        (uint8_t)((voltage_usable != 0U) &&
                  (sample->cell_voltage_v > 3.10f)),
        now_ms);

    FaultManager_UpdateCondition(
        FAULT_ID_OT,
        // 触发阈值60℃，恢复阈值55℃，中间5℃形成迟滞区。
        (uint8_t)((temperature_usable != 0U) &&
                  (sample->temperature_c > 60.0f)),
        (uint8_t)((temperature_usable != 0U) &&
                  (sample->temperature_c < 55.0f)),
        now_ms);

    FaultManager_UpdateCondition(
        FAULT_ID_NTC_OPEN,
        // NTC开路由Sensor分类结果触发；恢复要求NTC正常且温度可用。
        (uint8_t)((fresh != 0U) &&
                  (sample->ntc_input == NTC_INPUT_OPEN_SUSPECT)),
        (uint8_t)(temperature_usable != 0U),
        now_ms);

    FaultManager_UpdateCondition(
        FAULT_ID_NTC_SHORT,
        // NTC短路由Sensor分类结果触发；恢复要求NTC正常且温度可用。
        (uint8_t)((fresh != 0U) &&
                  (sample->ntc_input == NTC_INPUT_SHORT_SUSPECT)),
        (uint8_t)(temperature_usable != 0U),
        now_ms);

    FaultManager_UpdateCondition(
        FAULT_ID_SENSOR_DATA,
        // 仅在快照仍新鲜时判断字段矛盾，避免与ADC超时重复报告。
        (uint8_t)((fresh != 0U) && (consistent == 0U)),
        (uint8_t)((fresh != 0U) && (consistent != 0U)),
        now_ms);

    FaultManager_UpdateCondition(
        FAULT_ID_ADC_TIMEOUT,
        // 没有快照或快照年龄达到100ms时立即确认ADC超时。
        (uint8_t)(fresh == 0U), //fresh = 0：没有快照，或者快照年龄大于等于100ms
        (uint8_t)(fresh != 0U), //fresh = 1：存在快照，并且快照年龄小于100ms
        now_ms);

    // 所有传感器故障更新完成后，统一重建对外掩码。
    FaultManager_EndEvaluation();
}



/*
 * FaultManager_RequestManualClear()：处理一次人工恢复请求。
 *
 * requested_mask表示用户想清除哪些故障，并不代表这些故障一定会被清除。
 * 只有同时满足以下三项的位才进入eligible_mask：
 * 1. 本次确实请求清除；
 * 2. 该故障配置为人工锁存；
 * 3. 恢复条件已经稳定达到规定时间。
 *
 * 示例：请求清除OV和UV，即requested_mask=0x0003；如果只有OV恢复就绪，
 * eligible_mask最终只有0x0001，返回值也为0x0001，UV仍保持活动。
 */
uint16_t FaultManager_RequestManualClear(uint16_t requested_mask)
{
    uint8_t i;
    uint16_t eligible_mask;
    uint16_t cleared_mask = FAULT_MASK_NONE;

    /*
     * 三个条件必须同时满足：用户请求、故障已锁存、恢复已经稳定。
     * 因此按键不能清除仍处于异常条件下的故障。
     */
    eligible_mask = requested_mask &
                    g_fault_manager.latched_mask &
                    g_fault_manager.recovery_ready_mask;

    for (i = 0U; i < (uint8_t)FAULT_ID_COUNT; i++)
    {
        if ((eligible_mask & g_fault_config[i].mask) != 0U)
        {
            FaultItem_ClearConfirmed((FaultId_t)i,
                                     &g_fault_manager.items[i]);
            cleared_mask |= g_fault_config[i].mask;
        }
    }

    FaultManager_EndEvaluation();
    return cleared_mask;
}


/*
 * FaultManager_GetSnapshot — 取得一份完整、一致的故障管理器快照。
 *
 * BmsTask是故障管理器的唯一写入者；
 * CLI、CAN和诊断功能只能通过本接口读取副本。
 *
 * 复制期间使用短临界区，防止BmsTask在结构体复制到一半时抢占，
 * 从而避免调用者读到由新旧两轮数据拼成的快照。
 */
uint8_t FaultManager_GetSnapshot(
    FaultManagerSnapshot_t *snapshot)
{
    /*
     * 空指针保护：
     * 调用者没有提供有效的接收地址时，
     * 不能向该地址写入结构体。
     */
    if (snapshot == 0)
    {
        return 0U;
    }

    /*
     * 临界区只包含一次RAM结构体复制。
     *
     * 临界区内不能加入printf、Flash、CAN发送、
     * vTaskDelay或者其他可能长时间执行的操作。
     */
    taskENTER_CRITICAL();

    *snapshot = g_fault_manager;

    taskEXIT_CRITICAL();

    return 1U;
}


/*
 * 设置CLI测试注入掩码。
 *
 * FAULT_INJECT_ALLOWED_MASK会过滤SELF_CHECK和CAN硬件类故障，避免测试命令
 * 冒充真实硬件状态。传入0表示停止所有注入；注入只改变故障条件，不改变
 * SensorTask发布的真实电压和温度。
 */
void FaultManager_SetInjectionMask(uint16_t mask)
{
    /* 过滤不允许注入的位，避免伪造SELF_CHECK或真实CAN硬件状态。 */
    g_fault_inject_mask = mask & FAULT_INJECT_ALLOWED_MASK;
}


/* 返回当前有效的测试注入位，供CLI显示和故障日志标记来源。 */
uint16_t FaultManager_GetInjectionMask(void)
{
    return g_fault_inject_mask;
}
