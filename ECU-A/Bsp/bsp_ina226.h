/*
 * 文件名称：bsp_ina226.h
 *
 * 模块名称：INA226器件驱动
 *
 * 模块职责：
 * 1. 检查制造商ID和芯片ID，避免把错误设备当成INA226；
 * 2. 写入并回读配置寄存器和校准寄存器；
 * 3. 读取分流电压、母线电压和电流三个原始寄存器；
 * 4. 按当前硬件参数换算成nV、uV、uA和uW；
 * 5. 保存初始化、读取和底层I2C结果等诊断信息。
 *
 * 数据流：
 * bsp_i2c2返回16位原始寄存器值
 *              ↓
 * 本模块按INA226数据手册解释符号、LSB和校准参数
 *              ↓
 * CurrentTask得到一组带明确单位的INA226_Measurement_t
 *
 * 模块边界：
 * - 本模块不实现PB10/PB11时序，所有总线访问交给bsp_i2c2；
 * - 本模块不决定10ms采样周期，不发布跨任务快照；
 * - 本模块不做SOC积分、故障判断、CAN发送或负载控制。
 */
#ifndef BSP_INA226_H
#define BSP_INA226_H

/* 定义定长整数类型，确保寄存器和物理量宽度明确。 */
#include <stdint.h>

/* 使用I2C2_Status_t和I2C2寄存器读写接口。 */
#include "bsp_i2c2.h"

/* INA226器件层一次操作的返回状态。 */
typedef enum
{
    INA226_STATUS_OK = 0,                    /* 初始化或测量完整成功。 */
    INA226_STATUS_I2C_ERROR,                 /* 底层I2C事务失败，细节看last_i2c_status。 */
    INA226_STATUS_BAD_MANUFACTURER_ID,       /* 0xFE寄存器不是TI标识0x5449。 */
    INA226_STATUS_BAD_DIE_ID,                /* 0xFF寄存器的芯片型号位不是0x226。 */
    INA226_STATUS_CONFIG_VERIFY_FAILED,      /* 配置寄存器有效位回读与写入值不一致。 */
    INA226_STATUS_CALIBRATION_VERIFY_FAILED, /* 校准寄存器回读值不是0x0800。 */
    INA226_STATUS_INVALID_ARGUMENT           /* 调用者传入了空测量结构体地址。 */
} INA226_Status_t;

/*
 * 一次完整INA226测量结果。
 *
 * raw字段保留芯片原始寄存器，便于校准和排查；
 * 带单位字段供Current Service、SOC、CAN和CLI直接使用。
 */
typedef struct
{
    int16_t raw_shunt;       /* 分流电压寄存器原始补码，1bit=2.5uV，可正可负。 */
    uint16_t raw_bus;        /* 母线电压寄存器原始无符号值，1bit=1.25mV。 */
    int16_t raw_current;     /* 电流寄存器原始补码，1bit由校准值确定为25uA。 */
    int32_t shunt_voltage_nV;/* 分流电压，单位nV；用nV完整表示2.5uV的半微伏精度。 */
    uint32_t bus_voltage_uV; /* IN-侧母线电压，单位uV，数值始终非负。 */
    int32_t current_uA;      /* 电流，单位uA；本项目正数放电、负数充电。 */
    int32_t power_uW;        /* current_uA×bus_voltage_uV换算的功率，单位uW，保留方向符号。 */
} INA226_Measurement_t;

/* INA226器件层诊断快照，供CLI显示初始化和读取健康状态。 */
typedef struct
{
    uint32_t init_attempt_count;   /* 调用INA226_Init的总次数。 */
    uint32_t init_ok_count;        /* ID、配置和校准全部验证通过的初始化次数。 */
    uint32_t read_ok_count;        /* 三个测量寄存器全部读取并完成换算的次数。 */
    uint32_t read_fail_count;      /* 测量途中任一寄存器读取失败的次数。 */
    uint16_t manufacturer_id;      /* 最近一次读取的0xFE制造商ID原始值。 */
    uint16_t die_id;               /* 最近一次读取的0xFF芯片ID和修订号原始值。 */
    uint16_t config_readback;      /* 写配置后从0x00读回的原始值。 */
    uint16_t calibration_readback; /* 写校准值后从0x05读回的原始值。 */
    uint8_t initialized;           /* 1=最近一次初始化成功；0=尚未成功或最近初始化失败。 */
    uint8_t last_status;           /* 最近一次INA226操作结果，对应INA226_Status_t。 */
    uint8_t last_i2c_status;       /* 最近一次底层I2C操作结果，对应I2C2_Status_t。 */
} INA226_Diagnostics_t;

/* 清零全部INA226诊断数据；不访问硬件寄存器。 */
void INA226_ResetDiagnostics(void);

/* 检查器件身份、写入配置和校准值并回读验证。 */
INA226_Status_t INA226_Init(void);

/*
 * 连续读取分流电压、母线电压和电流，并完成定点换算。
 * 只有返回INA226_STATUS_OK时，measurement中的全部字段才是同次调用的新结果。
 */
INA226_Status_t INA226_ReadMeasurement(INA226_Measurement_t *measurement);

/* 原子复制器件层诊断快照；空指针会被安全忽略。 */
void INA226_GetDiagnostics(INA226_Diagnostics_t *diagnostics);

#endif /* BSP_INA226_H */
