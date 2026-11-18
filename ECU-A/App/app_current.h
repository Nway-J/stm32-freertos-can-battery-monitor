/*
 * 文件名称：app_current.h
 *
 * 模块名称：电流测量快照服务
 *
 * 模块职责：
 * 1. 接收CurrentTask已经完成换算的一组电流测量；
 * 2. 给测量增加序号、时间戳和有效标志，形成完整快照；
 * 3. 在短临界区内一次性发布，防止其他任务读到字段拼接的数据；
 * 4. 提供最新快照、新鲜度判断和任务级失败诊断。
 *
 * 输入：CurrentTask从bsp_ina226得到的uA、uV、nV、uW测量结果。
 * 输出：CAN、SOC和CLI可安全复制的CurrentSample_t。
 *
 * 模块边界：
 * - 不直接访问I2C2或INA226寄存器；
 * - 不决定采样周期，不创建FreeRTOS任务；
 * - 不执行SOC积分、CAN编码、故障判断或Flash保存。
 */
#ifndef APP_CURRENT_H
#define APP_CURRENT_H

#include <stdint.h>

/* 一帧已经完整发布的电流测量快照。 */
typedef struct
{
    uint32_t sequence;         /* 发布序号；从1开始，每成功发布一次加1，0表示未发布。 */
    uint32_t timestamp_ms;     /* INA226测量完成并发布时的系统毫秒时间戳。 */
    int32_t current_uA;        /* 电流，单位uA；正数放电，负数充电。 */
    uint32_t bus_voltage_uV;   /* INA226 IN-侧母线电压，单位uV。 */
    int32_t shunt_voltage_nV;  /* 分流电阻两端电压，单位nV，符号表示电流方向。 */
    int32_t power_uW;          /* 电流×母线电压得到的有符号功率，单位uW。 */
    uint8_t valid;             /* 1=该结构来自一次完整成功测量；0=尚无有效数据。 */
} CurrentSample_t;

/* Current Service任务级诊断，不重复替代I2C和INA226底层诊断。 */
typedef struct
{
    uint32_t publish_count;          /* 成功发布完整快照的累计次数。 */
    uint32_t init_fail_count;        /* CurrentTask初始化INA226失败的累计次数。 */
    uint32_t read_fail_count;        /* 初始化成功后，周期读取失败的累计次数。 */
    uint32_t consecutive_fail_count; /* 自最近一次成功发布后连续失败的次数。 */
    uint32_t overrun_count;          /* CurrentTask发现自己错过一个或多个10ms周期的次数。 */
    uint8_t last_ina_status;         /* 最近一次失败的INA226_Status_t数值；成功发布后清0。 */
    uint8_t last_i2c_status;         /* 最近一次失败的I2C2_Status_t数值；成功发布后清0。 */
} CurrentDiagnostics_t;

/* 上电时清空快照、序号和诊断信息；创建任务前调用一次。 */
void Current_ServiceInit(void);

/*
 * 发布一帧完整电流快照。
 * 所有物理量必须来自同一次INA226_ReadMeasurement调用；
 * 函数先在局部结构中组装，再在短临界区内整体替换全局快照。
 */
void Current_ServicePublish(int32_t current_uA,
                            uint32_t bus_voltage_uV,
                            int32_t shunt_voltage_nV,
                            int32_t power_uW,
                            uint32_t timestamp_ms);

/* 记录一次INA226初始化失败及其器件层、总线层原因。 */
void Current_ServiceRecordInitFailure(uint8_t ina_status,
                                      uint8_t i2c_status);

/* 记录一次周期测量失败；不会覆盖最后一帧成功快照。 */
void Current_ServiceRecordReadFailure(uint8_t ina_status,
                                      uint8_t i2c_status);

/* 记录CurrentTask周期超限，供诊断任务观察实时性。 */
void Current_ServiceRecordOverrun(void);

/* 将最新完整快照复制到sample；返回1表示存在快照，0表示无数据或参数无效。 */
uint8_t Current_GetLatest(CurrentSample_t *sample);

/*
 * 复制供CLI和CAN显示使用的8点滑动平均快照。
 * SOC、SOH及其他控制逻辑必须继续使用Current_GetLatest或本轮原始测量。
 */
uint8_t Current_GetLatestDisplay(CurrentSample_t *sample);

/* 判断快照是否有效且年龄严格小于max_age_ms。 */
uint8_t Current_IsFresh(const CurrentSample_t *sample,
                        uint32_t now_ms,
                        uint32_t max_age_ms);

/* 在短临界区内复制一份完整Current诊断快照。 */
void Current_GetDiagnostics(CurrentDiagnostics_t *diagnostics);

#endif /* APP_CURRENT_H */
