/*
 * 文件名称：app_cli.c
 *
 * 模块名称：USART命令行诊断接口
 *
 * 当前数据流：
 * USART1接收中断读取一个字节
 *        ↓
 * BSP的64字节RX环形缓冲区暂存该字节
 *        ↓
 * DiagnosticTask调用CLI_Process()，取出字节交给CLI_HandleByte()
 *        ↓
 * g_cli_line拼成一行；收到回车或换行才执行CLI_ExecuteCommand()
 *        ↓
 * 按命令查询Sensor、BMS、FaultManager、CAN、Flash等模块，或执行测试操作
 *
 * 设计边界：
 * 1. 接收中断只存字节，不在中断里解析命令、printf或访问Flash；
 * 2. CLI_Process()非阻塞；每轮最多取16字节，避免占住诊断任务；
 * 3. 故障注入只改变FaultManager的测试触发条件，不修改ADC真实数据，
 *    也不直接设置已经确认的活动故障码；
 * 4. 本模块不是串口发送仲裁器：多个任务同时printf时仍可能交叉打印。
 */

#include "app_cli.h"

#include <stdio.h>
#include <string.h>

#include "stm32f10x.h"
#include "app_bms_state.h"
#include "app_fault_manager.h"
#include "app_flash_log.h"
#include "app_health_monitor.h"
#include "app_sensor.h"
#include "app_current.h"
#include "app_soc.h"
#include "app_soc_storage.h"
#include "bsp_can.h"
#include "bsp_i2c2.h"
#include "bsp_ina226.h"
#include "bsp_tim.h"
#include "bsp_usart.h"


/* 包含结尾\0，实际允许输入31个可见字符。 */
#define CLI_LINE_BUFFER_SIZE       32U

/* 单次CLI_Process最多取走的字符数，限制一次调用的执行时间。 */
#define CLI_MAX_CHARS_PER_PROCESS  16U


/* CLI行缓冲：保存已经从RX环形缓冲取出、但尚未按回车提交的字符。 */
static char g_cli_line[CLI_LINE_BUFFER_SIZE];
/* 当前字符数不包含字符串末尾的'\0'，最大值为31。 */
static uint8_t g_cli_line_length = 0U;

/* 已提交命令数（包括未知命令）和未知/不支持命令数，供Keil Watch观察。 */
volatile uint32_t g_cli_command_count = 0U;
volatile uint32_t g_cli_unknown_count = 0U;


/* 计数到0xFFFFFFFF后保持最大值，避免长期运行时回绕为0。 */
static void CLI_IncrementSaturated(volatile uint32_t *value)
{
    if (*value < 0xFFFFFFFFU)
    {
        (*value)++;
    }
}


/* 把BMS状态枚举转成可读文本；这里只查询，不修改状态机。 */
static const char *CLI_GetBmsStateName(BMS_State_t state)
{
    switch (state)
    {
        case BMS_INIT:
            return "INIT";
        case BMS_SELF_CHECK:
            return "SELF_CHECK";
        case BMS_STANDBY:
            return "STANDBY";
        case BMS_MONITOR:
            return "MONITOR";
        case BMS_FAULT:
            return "FAULT";
        default:
            return "UNKNOWN";
    }
}


/* 提示符“> ”表示CLI已准备接收下一条命令。 */
static void CLI_PrintPrompt(void)
{
    printf("> ");
}


/* 列出固件当前支持的命令；新增命令时应同步维护此处。 */
static void CLI_PrintHelp(void)
{
    printf("\r\nCommands:\r\n");
    printf("  help       - show command list\r\n");
    printf("  status     - show sensor and BMS state\r\n");
    printf("  fault      - show fault manager summary\r\n");
    printf("  fault inject <name> - inject a sensor fault\r\n");
    printf("  fault inject none   - stop fault injection\r\n");
    printf("  log        - print Flash V2 fault history\r\n");
    printf("  log clear  - erase Flash V2 fault history\r\n");
    printf("  can stats  - show CAN diagnostic counters\r\n");
    printf("  current    - show INA226 measurement and I2C diagnostics\r\n");
    printf("  soc        - show coulomb-counting SOC and NVM diagnostics\r\n");
    printf("  watchdog test - stop feeding IWDG and verify reset\r\n");
    printf("  reboot     - software reset ECU-A\r\n\r\n");
}


/*
 * 把16位位掩码逐位翻译为名称。一个掩码可以同时有多个故障，
 * 例如0x0005 = OV(0x0001) | OT(0x0004)，因此逐位if而不是switch。
 * 0只表示当前传入的掩码没有置位，输出文本“NONE”并非CAN报文字节。
 */
static void CLI_PrintFaultNames(uint16_t mask)
{
    if (mask == FAULT_MASK_NONE)
    {
        printf("NONE");
        return;
    }

    if ((mask & FAULT_MASK_OV) != 0U)           { printf("OV "); }
    if ((mask & FAULT_MASK_UV) != 0U)           { printf("UV "); }
    if ((mask & FAULT_MASK_OT) != 0U)           { printf("OT "); }
    if ((mask & FAULT_MASK_NTC_OPEN) != 0U)     { printf("NTC_OPEN "); }
    if ((mask & FAULT_MASK_NTC_SHORT) != 0U)    { printf("NTC_SHORT "); }
    if ((mask & FAULT_MASK_SENSOR_DATA) != 0U)  { printf("SENSOR_DATA "); }
    if ((mask & FAULT_MASK_ADC_TIMEOUT) != 0U)  { printf("ADC_TIMEOUT "); }
    if ((mask & FAULT_MASK_SELF_CHECK) != 0U)   { printf("SELF_CHECK "); }
    if ((mask & FAULT_MASK_CAN_DEGRADED) != 0U) { printf("CAN_DEGRADED "); }
    if ((mask & FAULT_MASK_CAN_BUS_OFF) != 0U)  { printf("CAN_BUS_OFF "); }
}


/*
 * status命令：临时读取BMS当前状态和Sensor最近发布的一帧快照。
 * sample是本函数自己的副本；SensorTask之后发布新快照不会改变它。
 * 本命令只是查看数据，不重新采样，也不重新判断故障。
 */
static void CLI_PrintStatus(void)
{
    SensorSample_t sample;  /* 从Sensor复制出的完整测量快照。 */
    uint32_t now_ms;        /* 查询时刻的系统毫秒Tick。 */
    uint32_t age_ms;        /* 快照年龄，供观察是否出现采集停滞。 */
    uint32_t voltage_mv;    /* 电池电压换成mV，避免串口浮点格式问题。 */
    int32_t temperature_dC; /* 温度换成0.1℃，保留负温度的符号。 */
    uint8_t sample_available;

    /* 先复制快照再读时间，避免快照时间戳比已读取的now_ms更新。 */
    sample_available = Sensor_GetLatestDisplay(&sample);
    now_ms = GetTick();

    printf("\r\n[STATUS] State=%s Fault=0x%04X Tick=%lums\r\n",
           CLI_GetBmsStateName(BMS_GetState()),
           (unsigned int)g_fault_code,
           (unsigned long)now_ms);

    /* 上电后尚无快照时不能使用sample中的未初始化字段。 */
    if (sample_available == 0U)
    {
        printf("[STATUS] Sensor=NO_DATA\r\n");
        return;
    }

    age_ms = Sensor_CalculateAgeMs(&sample, now_ms);

    printf("[STATUS] Sequence=%lu Age=%lums ADC0=%u ADC1=%u\r\n",
           (unsigned long)sample.sequence,
           (unsigned long)age_ms,
           (unsigned int)sample.adc_pa0,
           (unsigned int)sample.adc_pa1);

    /* 各字段独立检查有效标志，温度失效不妨碍显示有效电压。 */
    if (sample.voltage_valid != 0U)
    {
        voltage_mv = (uint32_t)(sample.cell_voltage_v * 1000.0f + 0.5f);
        printf("[STATUS] Cell=%lu.%02luV\r\n",
               (unsigned long)(voltage_mv / 1000UL),
               (unsigned long)((voltage_mv % 1000UL) / 10UL));
    }
    else
    {
        printf("[STATUS] Cell=INVALID\r\n");
    }

    if (sample.temperature_valid != 0U)
    {
        /* 正数加0.5、负数减0.5，再转整数，实现四舍五入到0.1℃。 */
        temperature_dC = (sample.temperature_c >= 0.0f) ?
            (int32_t)(sample.temperature_c * 10.0f + 0.5f) :
            (int32_t)(sample.temperature_c * 10.0f - 0.5f);

        /* 先打印负号，再取绝对值拆出整数位和小数位。 */
        if (temperature_dC < 0)
        {
            temperature_dC = -temperature_dC;
            printf("[STATUS] Temp=-%ld.%ldC\r\n",
                   (long)(temperature_dC / 10),
                   (long)(temperature_dC % 10));
        }
        else
        {
            printf("[STATUS] Temp=%ld.%ldC\r\n",
                   (long)(temperature_dC / 10),
                   (long)(temperature_dC % 10));
        }
    }
    else
    {
        printf("[STATUS] Temp=INVALID NTC=%u\r\n",
               (unsigned int)sample.ntc_input);
    }
}


/*
 * fault命令：查看故障管理器的汇总状态。
 * Active=已经确认且尚未清除；Latched=软件锁存；
 * Critical=需要进入FAULT的关键故障；RecoveryReady=满足恢复条件可清除；
 * Injected=CLI当前设置的测试条件，可能尚未经过确认，不能等同于Active。
 */
static void CLI_PrintFault(void)
{
    FaultManagerSnapshot_t snapshot;

    if (FaultManager_GetSnapshot(&snapshot) == 0U)
    {
        printf("\r\n[FAULT] Snapshot unavailable\r\n");
        return;
    }

    printf("\r\n[FAULT] Active=0x%04X Latched=0x%04X\r\n",
           (unsigned int)snapshot.active_mask,
           (unsigned int)snapshot.latched_mask);
    printf("[FAULT] Critical=0x%04X RecoveryReady=0x%04X\r\n",
           (unsigned int)snapshot.critical_mask,
           (unsigned int)snapshot.recovery_ready_mask);
    printf("[FAULT] Names=");
    CLI_PrintFaultNames(snapshot.active_mask);
    printf("\r\n");
    printf("[FAULT] Injected=0x%04X ",
           (unsigned int)FaultManager_GetInjectionMask());
    CLI_PrintFaultNames(FaultManager_GetInjectionMask());
    printf("\r\n");
}


/*
 * 把用户输入的名字映射到一个测试故障位。
 * name输入如“ov”或“none”；mask是输出地址，成功时写入对应位值。
 * 本函数只解析文字，不启动确认计时，也不改变真实采样。
 * SELF_CHECK和CAN硬件类故障不允许通过此命令伪造。
 * 返回1表示名称有效，返回0表示空指针或名称不支持。
 */
static uint8_t CLI_ParseInjectionName(const char *name,
                                      uint16_t *mask)
{
    if ((name == 0) || (mask == 0))
    {
        return 0U;
    }

    if (strcmp(name, "none") == 0)             { *mask = FAULT_MASK_NONE; }
    else if (strcmp(name, "ov") == 0)          { *mask = FAULT_MASK_OV; }
    else if (strcmp(name, "uv") == 0)          { *mask = FAULT_MASK_UV; }
    else if (strcmp(name, "ot") == 0)          { *mask = FAULT_MASK_OT; }
    else if (strcmp(name, "ntc_open") == 0)    { *mask = FAULT_MASK_NTC_OPEN; }
    else if (strcmp(name, "ntc_short") == 0)   { *mask = FAULT_MASK_NTC_SHORT; }
    else if (strcmp(name, "sensor_data") == 0) { *mask = FAULT_MASK_SENSOR_DATA; }
    else if (strcmp(name, "adc_timeout") == 0) { *mask = FAULT_MASK_ADC_TIMEOUT; }
    else
    {
        return 0U;
    }

    return 1U;
}


/*
 * fault inject命令：设置或撤销注入掩码。
 * 例如“fault inject ov”使过压的trip条件在FaultManager入口被强制为1，
 * 随后的500ms确认、锁存、报警、CAN通知、日志入队仍走正常业务流程。
 * “fault inject none”只撤销注入，已确认故障仍按恢复规则处理。
 */
static void CLI_SetFaultInjection(const char *name)
{
    uint16_t mask;

    if (CLI_ParseInjectionName(name, &mask) == 0U)
    {
        CLI_IncrementSaturated(&g_cli_unknown_count);
        printf("\r\n[CLI] Unsupported injection: %s\r\n", name);
        printf("[CLI] Use ov, uv, ot, ntc_open, ntc_short, "
               "sensor_data, adc_timeout or none\r\n");
        return;
    }

    /* 通过公共接口写入注入配置，不直接写ADC值或g_fault_code。 */
    FaultManager_SetInjectionMask(mask);

    printf("\r\n[CLI] Fault injection=0x%04X ",
           (unsigned int)mask);
    CLI_PrintFaultNames(mask);
    printf("\r\n");

    if (mask == FAULT_MASK_NONE)
    {
        printf("[CLI] Injection stopped; normal recovery rules now apply\r\n");
    }
    else
    {
        printf("[CLI] Real sensor values are unchanged\r\n");
    }
}


/*
 * can stats命令：读取CAN驱动当前状态与自上电以来的累计计数。
 * LastResult是最近一次发送调用的结果，不代表所有历史发送都成功；
 * BusOffActive是当前状态，TxOK/TxFail/BusOff/Recovery是累计次数。
 */
static void CLI_PrintCanStats(void)
{
    printf("\r\n[CAN] LastResult=%u BusOffActive=%u ESR=0x%08lX\r\n",
           (unsigned int)g_can_last_send_result,
           (unsigned int)g_can_bus_off_active,
           (unsigned long)g_can_last_esr);
    printf("[CAN] TxOK=%lu TxFail=%lu BusOff=%lu Recovery=%lu\r\n",
           (unsigned long)g_can_tx_ok_count,
           (unsigned long)g_can_tx_fail_count,
           (unsigned long)g_can_bus_off_count,
           (unsigned long)g_can_recovery_count);
}


/* 把I2C2状态枚举转换成便于串口排查的短文本。 */
static const char *CLI_GetI2CStatusName(uint8_t status)
{
    switch ((I2C2_Status_t)status)
    {
        case I2C2_STATUS_OK:              return "OK";
        case I2C2_STATUS_NACK:            return "NACK";
        case I2C2_STATUS_TIMEOUT:         return "TIMEOUT";
        case I2C2_STATUS_BUS_BUSY:        return "BUS_BUSY";
        case I2C2_STATUS_BUS_ERROR:       return "BUS_ERROR";
        case I2C2_STATUS_RECOVERY_FAILED: return "RECOVERY_FAILED";
        case I2C2_STATUS_INVALID_ARGUMENT:return "INVALID_ARGUMENT";
        default:                          return "UNKNOWN";
    }
}


/* 把INA226初始化/读取状态转换成短文本；不在这里重新访问硬件。 */
static const char *CLI_GetINA226StatusName(uint8_t status)
{
    switch ((INA226_Status_t)status)
    {
        case INA226_STATUS_OK:                       return "OK";
        case INA226_STATUS_I2C_ERROR:                return "I2C_ERROR";
        case INA226_STATUS_BAD_MANUFACTURER_ID:      return "BAD_MAN_ID";
        case INA226_STATUS_BAD_DIE_ID:               return "BAD_DIE_ID";
        case INA226_STATUS_CONFIG_VERIFY_FAILED:     return "CONFIG_VERIFY";
        case INA226_STATUS_CALIBRATION_VERIFY_FAILED:return "CAL_VERIFY";
        case INA226_STATUS_INVALID_ARGUMENT:         return "INVALID_ARGUMENT";
        default:                                     return "UNKNOWN";
    }
}


/* current命令只复制已发布快照和诊断统计，不直接访问I2C硬件。 */
static void CLI_PrintCurrent(void)
{
    CurrentSample_t sample; /* CurrentTask发布的最新测量快照。 */
    CurrentDiagnostics_t current_diagnostics; /* 服务层发布与失败统计。 */
    INA226_Diagnostics_t ina_diagnostics;     /* 器件ID、配置和读取统计。 */
    I2C2_Diagnostics_t i2c_diagnostics;       /* I2C事务和恢复统计。 */
    uint32_t now_ms;             /* 打印时刻的TIM3毫秒时间。 */
    uint32_t age_ms;             /* 快照年龄；正常情况下now-stamp。 */
    uint32_t future_skew_ms;     /* 快照时间比读取时间靠后的并发偏差。 */
    int32_t signed_age_ms;       /* 用有符号差判断是否出现未来时间戳。 */
    uint32_t absolute_current;   /* 电流绝对值，便于无浮点格式化。 */
    uint32_t absolute_shunt;     /* 分流电压绝对值，单位nV。 */
    uint32_t absolute_power;     /* 功率绝对值，单位uW。 */

    Current_GetDiagnostics(&current_diagnostics);
    INA226_GetDiagnostics(&ina_diagnostics);
    BSP_I2C2_GetDiagnostics(&i2c_diagnostics);

    printf("\r\n[CURRENT] INA=%s I2C=%s Init=%u\r\n",
           CLI_GetINA226StatusName(ina_diagnostics.last_status),
           CLI_GetI2CStatusName(i2c_diagnostics.last_status),
           (unsigned int)ina_diagnostics.initialized);

    if (Current_GetLatestDisplay(&sample) == 0U)
    {
        printf("[CURRENT] Sample=NO_DATA\r\n");
    }
    else
    {
        /*
         * 必须先复制快照，再读取当前时间。
         * 如果先读now_ms，CurrentTask可能随后发布一帧时间戳更大的
         * 新快照，unsigned减法就会显示成接近UINT32_MAX的假年龄。
         */
        now_ms = GetTick();
        signed_age_ms = (int32_t)(now_ms - sample.timestamp_ms);
        if (signed_age_ms < 0)
        {
            age_ms = 0U;
            future_skew_ms = sample.timestamp_ms - now_ms;
        }
        else
        {
            age_ms = (uint32_t)signed_age_ms;
            future_skew_ms = 0U;
        }
        /* printf不使用浮点格式，拆成符号、整数部分和三位小数。 */
        absolute_current = (sample.current_uA < 0) ?
            (uint32_t)(-sample.current_uA) : (uint32_t)sample.current_uA;
        absolute_shunt = (sample.shunt_voltage_nV < 0) ?
            (uint32_t)(-sample.shunt_voltage_nV) :
            (uint32_t)sample.shunt_voltage_nV;
        absolute_power = (sample.power_uW < 0) ?
            (uint32_t)(-sample.power_uW) : (uint32_t)sample.power_uW;

        printf("[CURRENT] Seq=%lu Stamp=%lums Now=%lums Age=%lums Skew=%lums Fresh=%u\r\n",
               (unsigned long)sample.sequence,
               (unsigned long)sample.timestamp_ms,
               (unsigned long)now_ms,
               (unsigned long)age_ms,
               (unsigned long)future_skew_ms,
               (unsigned int)Current_IsFresh(&sample, now_ms, 100U));
        printf("[CURRENT] I=%s%lu.%02lumA Bus=%lu.%02luV\r\n",
               (sample.current_uA < 0) ? "-" : "+",
               (unsigned long)(absolute_current / 1000UL),
               (unsigned long)((absolute_current % 1000UL) / 10UL),
               (unsigned long)(sample.bus_voltage_uV / 1000000UL),
               (unsigned long)((sample.bus_voltage_uV % 1000000UL) /
                               10000UL));
        printf("[CURRENT] Shunt=%s%lu.%03lumV Power=%s%lu.%03lumW\r\n",
               (sample.shunt_voltage_nV < 0) ? "-" : "+",
               (unsigned long)(absolute_shunt / 1000000UL),
               (unsigned long)((absolute_shunt % 1000000UL) / 1000UL),
               (sample.power_uW < 0) ? "-" : "+",
               (unsigned long)(absolute_power / 1000UL),
               (unsigned long)(absolute_power % 1000UL));
    }

    printf("[CURRENT] Publish=%lu InitFail=%lu ReadFail=%lu Consecutive=%lu Overrun=%lu\r\n",
           (unsigned long)current_diagnostics.publish_count,
           (unsigned long)current_diagnostics.init_fail_count,
           (unsigned long)current_diagnostics.read_fail_count,
           (unsigned long)current_diagnostics.consecutive_fail_count,
           (unsigned long)current_diagnostics.overrun_count);
    printf("[I2C2] OK=%lu Fail=%lu NACK=%lu Timeout=%lu Busy=%lu BusErr=%lu Recovery=%lu/%lu\r\n",
           (unsigned long)i2c_diagnostics.transfer_ok_count,
           (unsigned long)i2c_diagnostics.transfer_fail_count,
           (unsigned long)i2c_diagnostics.nack_count,
           (unsigned long)i2c_diagnostics.timeout_count,
           (unsigned long)i2c_diagnostics.bus_busy_count,
           (unsigned long)i2c_diagnostics.bus_error_count,
           (unsigned long)i2c_diagnostics.recovery_ok_count,
           (unsigned long)i2c_diagnostics.recovery_fail_count);
    printf("[INA226] Man=0x%04X Die=0x%04X InitOK=%lu ReadOK=%lu ReadFail=%lu\r\n",
           (unsigned int)ina_diagnostics.manufacturer_id,
           (unsigned int)ina_diagnostics.die_id,
           (unsigned long)ina_diagnostics.init_ok_count,
           (unsigned long)ina_diagnostics.read_ok_count,
           (unsigned long)ina_diagnostics.read_fail_count);
    printf("[INA226] Config=0x%04X ExpectedBits=0x02DF Cal=0x%04X Expected=0x0800\r\n",
           (unsigned int)ina_diagnostics.config_readback,
           (unsigned int)ina_diagnostics.calibration_readback);
}

/* 把SOC初值来源转换成NVM、VOLTAGE或NONE文本。 */
static const char *CLI_GetSocSourceName(uint8_t source)
{
    if (source == (uint8_t)SOC_INIT_SOURCE_NVM)
    {
        return "NVM";
    }
    if (source == (uint8_t)SOC_INIT_SOURCE_VOLTAGE)
    {
        return "VOLTAGE";
    }
    return "NONE";
}

static const char *CLI_GetSohStateName(uint8_t state)
{
    return (state == (uint8_t)SOH_STATE_LEARNING) ?
        "LEARNING" : "WAIT_FULL";
}

/* soc命令只读取RAM快照和统计，不在DiagnosticTask里写Flash。 */
static void CLI_PrintSoc(void)
{
    SocSnapshot_t snapshot;           /* RAM中的SOC运行快照。 */
    SocStorageDiagnostics_t storage;  /* 双扇区扫描和写入统计。 */
    uint32_t remaining_mAh;           /* 剩余容量的整数mAh部分。 */
    uint32_t remaining_mAh_fraction;  /* 剩余容量的千分之一mAh部分。 */
    uint32_t learning_mAh;            /* 本次SOH学习已累计的整数mAh。 */
    uint32_t learning_mAh_fraction;   /* 本次学习容量的千分之一mAh。 */

    SocStorage_GetDiagnostics(&storage);

    if (Soc_GetSnapshot(&snapshot) == 0U)
    {
        printf("\r\n[SOC] Valid=0 Source=NONE\r\n");
    }
    else
    {
        /* 1mAh=3,600,000uA*s；按整数和三位小数拆分显示。 */
        remaining_mAh =
            (uint32_t)(snapshot.remaining_uAs / 3600000LL);
        remaining_mAh_fraction =
            (uint32_t)((snapshot.remaining_uAs % 3600000LL) / 3600LL);

        printf("\r\n[SOC] Valid=1 Source=%s SOC=%u.%02u%%\r\n",
               CLI_GetSocSourceName(snapshot.init_source),
               (unsigned int)(snapshot.soc_centi_percent / 100U),
               (unsigned int)(snapshot.soc_centi_percent % 100U));
        printf("[SOC] Remaining=%lu.%03lumAh Capacity=%lumAh Pending=%u\r\n",
               (unsigned long)remaining_mAh,
               (unsigned long)remaining_mAh_fraction,
               (unsigned long)(snapshot.rated_capacity_uAh / 1000UL),
               (unsigned int)snapshot.save_pending);
        printf("[SOC] Integrations=%lu Gaps=%lu Seq=%lu Time=%lums\r\n",
               (unsigned long)snapshot.integration_count,
               (unsigned long)snapshot.gap_count,
               (unsigned long)snapshot.sequence,
               (unsigned long)snapshot.timestamp_ms);

        learning_mAh =
            (uint32_t)(snapshot.soh_learning_uAs / 3600000LL);
        learning_mAh_fraction =
            (uint32_t)((snapshot.soh_learning_uAs % 3600000LL) / 3600LL);
        printf("[SOH] State=%s FullConfirm=%lums Learning=%lu.%03lumAh\r\n",
               CLI_GetSohStateName(snapshot.soh_state),
               (unsigned long)snapshot.soh_full_condition_ms,
               (unsigned long)learning_mAh,
               (unsigned long)learning_mAh_fraction);
        if (snapshot.soh_valid != 0U)
        {
            printf("[SOH] Valid=1 Capacity=%lumAh SOH=%u.%02u%%\r\n",
                   (unsigned long)(snapshot.soh_capacity_uAh / 1000UL),
                   (unsigned int)(snapshot.soh_centi_percent / 100U),
                   (unsigned int)(snapshot.soh_centi_percent % 100U));
        }
        else
        {
            printf("[SOH] Valid=0 Capacity=INVALID SOH=INVALID\r\n");
        }
    }

    printf("[SOC NVM] Restored=%u Sector=%u Index=%u Seq=%lu\r\n",
           (unsigned int)storage.restored_valid,
           (unsigned int)storage.active_sector,
           (unsigned int)storage.next_index,
           (unsigned long)storage.last_sequence);
    printf("[SOC NVM] Valid=%lu CRCFail=%lu Write=%lu/%lu Erase=%lu/%lu\r\n",
           (unsigned long)storage.scan_valid_count,
           (unsigned long)storage.crc_error_count,
           (unsigned long)storage.write_ok_count,
           (unsigned long)storage.write_fail_count,
           (unsigned long)storage.erase_count,
           (unsigned long)storage.erase_fail_count);
}


/*
 * 完整命令分发器：输入必须是以'\0'结尾的整行文本。
 * strcmp要求整行完全匹配；“fault inject ”用strncmp匹配固定前缀，
 * 后面的名称交给CLI_SetFaultInjection()。此函数在任务上下文运行。
 */
static void CLI_ExecuteCommand(const char *command)
{
    CLI_IncrementSaturated(&g_cli_command_count);

    if (strcmp(command, "help") == 0)
    {
        CLI_PrintHelp();
    }
    else if (strcmp(command, "status") == 0)
    {
        CLI_PrintStatus();
    }
    else if (strcmp(command, "fault") == 0)
    {
        CLI_PrintFault();
    }
    else if (strncmp(command, "fault inject ", 13U) == 0)
    {
        /* 前缀正好13个字符，&command[13]指向ov、uv或none的首字符。 */
        CLI_SetFaultInjection(&command[13]);
    }
    else if (strcmp(command, "log") == 0)
    {
        /* FlashLog模块负责读取历史记录并逐条输出，CLI不直接解码Flash。 */
        FlashLog_PrintAll();
    }
    else if (strcmp(command, "log clear") == 0)
    {
        /* 擦除、校验和索引管理留在FlashLog模块；失败时给出提示。 */
        if (FlashLog_Clear() == 0U)
        {
            printf("[CLI] Log clear failed; old write index preserved\r\n");
        }
    }
    else if (strcmp(command, "can stats") == 0)
    {
        CLI_PrintCanStats();
    }
    else if (strcmp(command, "current") == 0)
    {
        CLI_PrintCurrent();
    }
    else if (strcmp(command, "soc") == 0)
    {
        CLI_PrintSoc();
    }
    else if (strcmp(command, "watchdog test") == 0)
    {
        /*
         * 只让Health Monitor停止刷新IWDG，不主动调用软件复位。
         * 这样最终复位是否发生，可以真实证明独立看门狗在工作。
         */
        g_health_test_stop_feed = 1U;
        printf("\r\n[HEALTH] IWDG feed stopped for test\r\n");
        printf("[HEALTH] Hardware reset expected in about 4 seconds\r\n");
    }
    else if (strcmp(command, "reboot") == 0)
    {
        printf("\r\n[CLI] Software reset requested\r\n");
        /* 等待最后一个提示字节发出，避免复位截断这句话。 */
        USART1_WaitSendComplete();
        NVIC_SystemReset();
    }
    else
    {
        CLI_IncrementSaturated(&g_cli_unknown_count);
        printf("\r\n[CLI] Unknown command: %s\r\n", command);
        printf("[CLI] Type help for command list\r\n");
    }
}


/*
 * 处理一个已从BSP RX环形缓冲区取出的字节：行结束、退格、过滤或追加。
 * 这里的g_cli_line是“拼完整命令”的缓冲区，不是中断写入的RX环形缓冲区。
 */
static void CLI_HandleByte(uint8_t data)
{
    /* 回车或换行代表一条命令输入完成。 */
    if ((data == '\r') || (data == '\n'))
    {
        /* CR+LF中的第二个结束符不会产生一条空命令。 */
        if (g_cli_line_length == 0U)
        {
            return;
        }

        /* 写入C字符串结束符后，命令分发器才能安全使用strcmp。 */
        g_cli_line[g_cli_line_length] = '\0';
        printf("\r\n");
        CLI_ExecuteCommand(g_cli_line);
        /* 执行完清空行缓冲；CRLF里的第二个换行会因长度为0而被忽略。 */
        g_cli_line_length = 0U;
        g_cli_line[0] = '\0';
        CLI_PrintPrompt();
        return;
    }

    /* 支持退格键和Delete键修改尚未提交的命令。 */
    if ((data == 0x08U) || (data == 0x7FU))
    {
        if (g_cli_line_length > 0U)
        {
            g_cli_line_length--;
            g_cli_line[g_cli_line_length] = '\0';
            /* 回退光标、用空格擦掉旧字符、再次回退光标。 */
            USART1_SendString("\b \b");
        }
        return;
    }

    /* 仅保留ASCII 0x20~0x7E的可见字符；其他控制字符直接忽略。 */
    if ((data < 0x20U) || (data > 0x7EU))
    {
        return;
    }

    /* 末尾必须保留一个字节放'\0'；超长时整行清空并提示重输。 */
    if (g_cli_line_length >= (CLI_LINE_BUFFER_SIZE - 1U))
    {
        g_cli_line_length = 0U;
        g_cli_line[0] = '\0';
        printf("\r\n[CLI] Command too long, input cleared\r\n");
        CLI_PrintPrompt();
        return;
    }

    /* 追加一个字符，并始终维持合法的以'\0'结尾的C字符串。 */
    g_cli_line[g_cli_line_length] = (char)data;
    g_cli_line_length++;
    g_cli_line[g_cli_line_length] = '\0';

    /* 本机回显；若串口工具启用了本地回显，应关闭本地回显。 */
    USART1_SendByte(data);
}


/* main在启动调度器前调用一次：清空CLI状态并输出首次提示符。 */
void CLI_Init(void)
{
    g_cli_line_length = 0U;
    g_cli_line[0] = '\0';
    g_cli_command_count = 0U;
    g_cli_unknown_count = 0U;

    printf("[CLI] Diagnostic terminal ready. Type help.\r\n");
    CLI_PrintPrompt();
}



/*
 * DiagnosticTask周期调用的非阻塞入口。
 * USART1_ReadByteNonBlocking()读的是软件RX环形缓冲区，不直接读DR；
 * 无字节立即退出，每轮最多消费16个字节，剩余字节留到下次调用。
 */
void CLI_Process(void)
{
    uint8_t data;            /* 当前从RX环形缓冲区取出的一个字节。 */
    uint8_t processed_count; /* 本轮已处理字节数，用于限制单轮工作量。 */

    processed_count = 0U;

    while ((processed_count < CLI_MAX_CHARS_PER_PROCESS) &&
           (USART1_ReadByteNonBlocking(&data) != 0U))
    {
        CLI_HandleByte(data);
        processed_count++;
    }
}
