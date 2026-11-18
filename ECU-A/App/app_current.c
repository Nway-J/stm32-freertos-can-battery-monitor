/*
 * 文件名称：app_current.c
 *
 * 数据流：CurrentTask局部测量 → 局部new_sample → 短临界区整体发布
 *                                      ↓
 *                         CAN、SOC和CLI复制最新快照
 *
 * 快照发布只在短临界区中复制已经换算完成的结构体。
 * I2C访问、乘除计算和串口输出都不允许放入临界区。
 * 这样临界区只保护“复合数据一致性”，不会用关中断包住慢外设操作。
 */
#include "app_current.h"

#include "FreeRTOS.h"
#include "task.h"

/* 只用于CLI、CAN和OLED显示的电流测量窗口。 */
#define CURRENT_DISPLAY_WINDOW 8U

/* 最近一次完整成功发布的快照；失败读取不会修改它。 */
static CurrentSample_t g_latest_current_sample;

/* 电流、母线电压和分流电压已经过滑动平均的显示快照。 */
static CurrentSample_t g_latest_current_display_sample;

/* CurrentTask是这些窗口状态的唯一写入者。 */
static int32_t g_current_window[CURRENT_DISPLAY_WINDOW];
static uint32_t g_bus_voltage_window[CURRENT_DISPLAY_WINDOW];
static int32_t g_shunt_voltage_window[CURRENT_DISPLAY_WINDOW];
static int64_t g_current_sum = 0LL;
static uint64_t g_bus_voltage_sum = 0ULL;
static int64_t g_shunt_voltage_sum = 0LL;
static uint8_t g_current_window_count = 0U;
static uint8_t g_current_window_index = 0U;

/* 已经通过10mA/10mV量化和死区判定的显示保持值。 */
static int32_t g_display_current_uA = 0L;
static uint32_t g_display_bus_voltage_uV = 0UL;
static uint8_t g_current_display_initialized = 0U;

/* 把有符号微安值四舍五入到最接近的10mA档位。 */
static int32_t Current_QuantizeTenMilliamp(int32_t value_uA)
{
    int64_t magnitude;

    if (value_uA >= 0L)
    {
        return (int32_t)((((int64_t)value_uA + 5000LL) / 10000LL) *
                         10000LL);
    }

    magnitude = -(int64_t)value_uA;
    return (int32_t)(-(((magnitude + 5000LL) / 10000LL) * 10000LL));
}

/* 返回两个有符号电流值之间的绝对差，使用64位避免减法溢出。 */
static uint64_t Current_AbsoluteDifference(int32_t left,
                                           int32_t right)
{
    int64_t difference = (int64_t)left - (int64_t)right;

    return (difference < 0LL) ?
        (uint64_t)(-difference) : (uint64_t)difference;
}

/* Current Service累计诊断状态，只通过本模块接口读写。 */
static CurrentDiagnostics_t g_current_diagnostics;

/* 下一次成功发布所依据的序号基准；0专门保留为“从未发布”。 */
static uint32_t g_current_sequence = 0U;

/* 0=尚无有效快照；1=g_latest_current_sample可以复制给消费者。 */
static uint8_t g_current_sample_available = 0U;

/* 饱和递增诊断计数，避免长期运行后从0xFFFFFFFF回绕到0。 */
static void Current_IncrementSaturated(uint32_t *value)
{
    if (*value < 0xFFFFFFFFUL)
    {
        (*value)++;
    }
}

void Current_ServiceInit(void)
{
    /* 全零局部对象保证结构体将来增加字段时也会被初始化。 */
    CurrentSample_t empty_sample = {0};
    CurrentDiagnostics_t empty_diagnostics = {0};
    uint8_t index;

    /* 此函数在调度器启动前调用，不需要临界区。 */
    g_latest_current_sample = empty_sample;
    g_latest_current_display_sample = empty_sample;
    g_current_diagnostics = empty_diagnostics;
    g_current_sequence = 0U;
    g_current_sample_available = 0U;
    g_current_sum = 0LL;
    g_bus_voltage_sum = 0ULL;
    g_shunt_voltage_sum = 0LL;
    g_current_window_count = 0U;
    g_current_window_index = 0U;
    g_display_current_uA = 0L;
    g_display_bus_voltage_uV = 0UL;
    g_current_display_initialized = 0U;

    for (index = 0U; index < CURRENT_DISPLAY_WINDOW; index++)
    {
        g_current_window[index] = 0L;
        g_bus_voltage_window[index] = 0UL;
        g_shunt_voltage_window[index] = 0L;
    }
}

void Current_ServicePublish(int32_t current_uA, //电流
                            uint32_t bus_voltage_uV, //IN−侧母线电压（用于计算功率）
                            int32_t shunt_voltage_nV, //电阻两端压差-分流电压（计算电流）
                            int32_t power_uW, //功率
                            uint32_t timestamp_ms)
{
    CurrentSample_t new_sample; /* 临界区外组装的完整候选快照。 */
    CurrentSample_t display_sample; /* 本轮计算完成的显示快照。 */
    uint32_t next_sequence;     /* 本次发布使用的新序号。 */
    int32_t average_current_uA;
    uint32_t average_bus_voltage_uV;
    int64_t display_power_wide; /* 防止平均电流乘电压时32位溢出。 */

    /* 正常情况序号递增；uint32_t溢出后会暂时得到0。 */
    next_sequence = g_current_sequence + 1U;

    /* 跳过0，始终让sequence=0只表示“从未发布有效快照”。 */
    if (next_sequence == 0U)
    {
        next_sequence = 1U;
    }

    /* 所有字段先写局部结构，期间其他任务仍可安全读取上一帧。 */
    new_sample.sequence = next_sequence;
    new_sample.timestamp_ms = timestamp_ms;
    new_sample.current_uA = current_uA;
    new_sample.bus_voltage_uV = bus_voltage_uV;
    new_sample.shunt_voltage_nV = shunt_voltage_nV;
    new_sample.power_uW = power_uW;
    new_sample.valid = 1U;

    /* 窗口填满后先移除最旧样本，再写入本轮新样本。 */
    if (g_current_window_count < CURRENT_DISPLAY_WINDOW)
    {
        g_current_window_count++;
    }
    else
    {
        g_current_sum -= g_current_window[g_current_window_index];
        g_bus_voltage_sum -=
            g_bus_voltage_window[g_current_window_index];
        g_shunt_voltage_sum -=
            g_shunt_voltage_window[g_current_window_index];
    }

    g_current_window[g_current_window_index] = current_uA;
    g_bus_voltage_window[g_current_window_index] = bus_voltage_uV;
    g_shunt_voltage_window[g_current_window_index] = shunt_voltage_nV;
    g_current_sum += current_uA;
    g_bus_voltage_sum += bus_voltage_uV;
    g_shunt_voltage_sum += shunt_voltage_nV;

    g_current_window_index++;
    if (g_current_window_index >= CURRENT_DISPLAY_WINDOW)
    {
        g_current_window_index = 0U;
    }

    display_sample = new_sample;
    average_current_uA =
        (int32_t)(g_current_sum / (int64_t)g_current_window_count);
    average_bus_voltage_uV =
        (uint32_t)(g_bus_voltage_sum /
                   (uint64_t)g_current_window_count);
    display_sample.shunt_voltage_nV =
        (int32_t)(g_shunt_voltage_sum /
                  (int64_t)g_current_window_count);

    /*
     * 首帧立即量化。以后只有平均值越过10mA或10mV死区才更新，
     * 因此小噪声不会让CLI、CAN和OLED的末位来回变化。
     */
    if (g_current_display_initialized == 0U)
    {
        g_display_current_uA =
            Current_QuantizeTenMilliamp(average_current_uA);
        g_display_bus_voltage_uV =
            ((average_bus_voltage_uV + 5000UL) / 10000UL) * 10000UL;
        g_current_display_initialized = 1U;
    }
    else
    {
        if (Current_AbsoluteDifference(average_current_uA,
                                       g_display_current_uA) >= 10000ULL)
        {
            g_display_current_uA =
                Current_QuantizeTenMilliamp(average_current_uA);
        }

        if (((average_bus_voltage_uV >= g_display_bus_voltage_uV) &&
             ((average_bus_voltage_uV - g_display_bus_voltage_uV) >=
              10000UL)) ||
            ((average_bus_voltage_uV < g_display_bus_voltage_uV) &&
             ((g_display_bus_voltage_uV - average_bus_voltage_uV) >=
              10000UL)))
        {
            g_display_bus_voltage_uV =
                ((average_bus_voltage_uV + 5000UL) / 10000UL) * 10000UL;
        }
    }

    display_sample.current_uA = g_display_current_uA;
    display_sample.bus_voltage_uV = g_display_bus_voltage_uV;

    /* uA乘uV后除以10^6得到uW。 */
    display_power_wide =
        ((int64_t)display_sample.current_uA *
         (int64_t)display_sample.bus_voltage_uV) / 1000000LL;
    if (display_power_wide > 2147483647LL)
    {
        display_sample.power_uW = 2147483647L;
    }
    else if (display_power_wide < (-2147483647LL - 1LL))
    {
        display_sample.power_uW = (-2147483647L - 1L);
    }
    else
    {
        display_sample.power_uW = (int32_t)display_power_wide;
    }

    /*
     * 从这里开始只执行RAM赋值；短暂禁止任务切换和受控中断，
     * 防止消费者在结构体复制到一半时读取到新旧字段混合结果。
     */
    taskENTER_CRITICAL();
    g_latest_current_sample = new_sample;
    g_latest_current_display_sample = display_sample;
    g_current_sequence = next_sequence;
    g_current_sample_available = 1U;

    /* 发布成功意味着本轮链路恢复，清零连续失败数和最近错误码。 */
    Current_IncrementSaturated(&g_current_diagnostics.publish_count);
    g_current_diagnostics.consecutive_fail_count = 0U;
    g_current_diagnostics.last_ina_status = 0U;
    g_current_diagnostics.last_i2c_status = 0U;
    taskEXIT_CRITICAL();
}

/* 记录一次INA226初始化失败及其器件层、总线层原因。 */
void Current_ServiceRecordInitFailure(uint8_t ina_status,
                                      uint8_t i2c_status)
{
    /* 多字段诊断更新作为一个一致操作完成。 */
    taskENTER_CRITICAL();
    Current_IncrementSaturated(&g_current_diagnostics.init_fail_count);
    Current_IncrementSaturated(&g_current_diagnostics.consecutive_fail_count);
    g_current_diagnostics.last_ina_status = ina_status;
    g_current_diagnostics.last_i2c_status = i2c_status;
    taskEXIT_CRITICAL();
}

/* 记录一次周期测量失败；不会覆盖最后一帧成功快照。 */
void Current_ServiceRecordReadFailure(uint8_t ina_status,
                                      uint8_t i2c_status)
{
    /*
     * 这里只更新诊断，不清空g_latest_current_sample。
     * 消费者可继续看到最后有效值，但必须用时间戳判断它是否已经过期。
     */
    taskENTER_CRITICAL();
    Current_IncrementSaturated(&g_current_diagnostics.read_fail_count);
    Current_IncrementSaturated(&g_current_diagnostics.consecutive_fail_count);
    g_current_diagnostics.last_ina_status = ina_status;
    g_current_diagnostics.last_i2c_status = i2c_status;
    taskEXIT_CRITICAL();
}


/* 记录CurrentTask周期超限，供诊断任务观察实时性。 */
void Current_ServiceRecordOverrun(void)
{
    /* overrun是调度实时性指标，与INA226/I2C通信错误分开统计。 */
    taskENTER_CRITICAL();
    Current_IncrementSaturated(&g_current_diagnostics.overrun_count);
    taskEXIT_CRITICAL();
}

/* 将最新完整快照复制到sample；返回1表示存在快照，0表示无数据或参数无效。 */
uint8_t Current_GetLatest(CurrentSample_t *sample)
{
    uint8_t available; /* 保存进入临界区时是否已有有效快照。 */

    /* 调用者没有提供输出地址时返回失败。 */
    if (sample == 0)
    {
        return 0U;
    }

    /* 与发布端使用同一种保护，保证复制的是一整帧一致快照。 */
    taskENTER_CRITICAL();
    available = g_current_sample_available;

    /* 未发布过有效数据时保持调用者原对象不变。 */
    if (available != 0U)
    {
        *sample = g_latest_current_sample;
    }
    taskEXIT_CRITICAL();

    return available;
}

/* 将最新显示平均快照复制给CLI或CAN。 */
uint8_t Current_GetLatestDisplay(CurrentSample_t *sample)
{
    uint8_t available;

    if (sample == 0)
    {
        return 0U;
    }

    taskENTER_CRITICAL();
    available = g_current_sample_available;
    if (available != 0U)
    {
        *sample = g_latest_current_display_sample;
    }
    taskEXIT_CRITICAL();

    return available;
}

/* 判断快照是否有效且年龄严格小于max_age_ms。 */
uint8_t Current_IsFresh(const CurrentSample_t *sample,
                        uint32_t now_ms,
                        uint32_t max_age_ms)
{
    /* 空指针、无效标志或保留序号0都不能视为可用数据。 */
    if ((sample == 0) ||
        (sample->valid == 0U) ||
        (sample->sequence == 0U))
    {
        return 0U;
    }

    /* age等于阈值时已经超时，所以新鲜范围是0到max_age_ms-1。 */
    /*
     * 无符号时间差允许32位毫秒计数器自然回绕。
     * 调用者必须使用与timestamp_ms相同且不早于采样时刻的时间源。
     */
    if ((uint32_t)(now_ms - sample->timestamp_ms) >= max_age_ms)
    {
        return 0U;
    }

    return 1U;
}

/* 获取一份Current诊断快照。 */
void Current_GetDiagnostics(CurrentDiagnostics_t *diagnostics)
{
    /* 空输出地址直接忽略，避免非法写内存。 */
    if (diagnostics == 0)
    {
        return;
    }

    /* 结构体整体复制需要短临界区，避免各计数来自不同瞬间。 */
    taskENTER_CRITICAL();
    *diagnostics = g_current_diagnostics;
    taskEXIT_CRITICAL();
}
