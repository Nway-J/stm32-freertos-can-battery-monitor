/*
 * 文件名称：bsp_ina226.c
 *
 * 模块作用：把INA226寄存器协议转换成带单位的电流、电压和功率结果。
 *
 * 硬件参数：Rshunt=0.1Ω，Current_LSB=25µA/bit。
 * CAL=0.00512/(25µA×0.1Ω)=2048=0x0800。
 * 配置为分流+总线连续转换、两者588µs、4次平均，
 * 一组平均结果约每4.704ms更新一次。
 *
 * 为什么不用浮点数：
 * STM32F103没有硬件FPU。这里统一使用nV、uV、uA和uW整数，
 * 既保留所需分辨率，也避免在10ms CurrentTask中执行浮点运算。
 */
#include "bsp_ina226.h"

#include "stm32f10x.h"

/* 当前PCB由INA226的A0/A1连接方式确定的7位I2C地址。 */
#define INA226_ADDRESS_7BIT            0x44U

/* INA226内部寄存器地址。 */
#define INA226_REG_CONFIG              0x00U  //设置
#define INA226_REG_SHUNT_VOLTAGE       0x01U  //分流电压
#define INA226_REG_BUS_VOLTAGE         0x02U  //母线电压
#define INA226_REG_CURRENT             0x04U  //电流
#define INA226_REG_CALIBRATION         0x05U  //校准寄存器
#define INA226_REG_MANUFACTURER_ID     0xFEU  //制造商编号
#define INA226_REG_DIE_ID              0xFFU  //设备编号

/* TI固定制造商ID，以及INA226芯片ID字段的校验值。 */
#define INA226_EXPECTED_MANUFACTURER   0x5449U
/* DIE_ID低4位是修订号，会随芯片版本变化，因此不参加型号比较。 */
#define INA226_EXPECTED_DIE_MASK       0xFFF0U
#define INA226_EXPECTED_DIE            0x2260U

/*
 * 0x02DF：AVG=4次，VBUSCT=588us，VSHCT=588us，MODE=连续测量分流+总线。
 */
#define INA226_CONFIG_VALUE            0x02DFU
/* D14:D12为保留位，硬件可能固定读回为100b；只校验D11:D0配置。 */
#define INA226_CONFIG_VERIFY_MASK       0x0FFFU
/* 按0.1Ω分流电阻和25uA/bit计算出的校准寄存器值。 */
#define INA226_CALIBRATION_VALUE       0x0800U
/* 电流寄存器每1bit代表25uA；L后缀确保乘法至少按32位有符号数执行。 */
#define INA226_CURRENT_LSB_UA          25L

/* INA226器件层累计诊断状态，只有本文件写入。 */
static INA226_Diagnostics_t g_ina226_diagnostics;

/* 计数器饱和递增，避免达到32位最大值后回绕为0。 */
static void INA226_IncrementSaturated(uint32_t *value)
{
    if (*value < 0xFFFFFFFFUL)
    {
        (*value)++;
    }
}


/// @brief 读取INA226指定寄存器的16位值。
/// @param register_address 寄存器地址。
/// @param value 指向存储读取结果的16位变量的指针。
/// @return 返回INA226状态码，指示操作是否成功。
static INA226_Status_t INA226_ReadRegister(uint8_t register_address,
                                            uint16_t *value)
{
    I2C2_Status_t i2c_status; /* 保存底层I2C读事务的详细结果。 */

    /* 器件地址固定为0x44，调用者只需要给出内部寄存器地址。 */
    i2c_status = BSP_I2C2_ReadRegister16(INA226_ADDRESS_7BIT,
                                         register_address,
                                         value);
    /* 即使器件层只返回I2C_ERROR，也保留底层NACK/超时等具体原因。 */
    g_ina226_diagnostics.last_i2c_status = (uint8_t)i2c_status;

    /* 把所有底层I2C失败统一映射成器件层I2C_ERROR。 */
    if (i2c_status != I2C2_STATUS_OK)
    {
        return INA226_STATUS_I2C_ERROR;
    }

    return INA226_STATUS_OK;
}

/*用于通过 I2C 接口向 INA226 设备的指定寄存器写入 16 位值。
 *该函数首先调用 BSP_I2C2_WriteRegister16 进行写操作，
 *并根据 I2C 状态返回相应的状态码，
 *处理过程中会保存最后的 I2C 状态以供诊断。
 */
static INA226_Status_t INA226_WriteRegister(uint8_t register_address,
                                             uint16_t value)
{
    I2C2_Status_t i2c_status; /* 保存底层I2C写事务的详细结果。 */

    /* INA226所有配置寄存器均按高字节在前发送。 */
    i2c_status = BSP_I2C2_WriteRegister16(INA226_ADDRESS_7BIT,
                                          register_address,
                                          value);
    g_ina226_diagnostics.last_i2c_status = (uint8_t)i2c_status;

    if (i2c_status != I2C2_STATUS_OK)
    {
        return INA226_STATUS_I2C_ERROR;
    }

    return INA226_STATUS_OK;
}

/* 清零全部INA226诊断数据；不访问硬件寄存器。 */
void INA226_ResetDiagnostics(void)
{
    /* 聚合初始化保证未来结构体新增字段时也会自动清零。 */
    INA226_Diagnostics_t empty = {0};
    g_ina226_diagnostics = empty;
}

/* 检查器件身份、写入配置和校准值并回读验证。 */
INA226_Status_t INA226_Init(void)
{
    INA226_Status_t status; /* 保存当前初始化步骤的结果；失败时原样带到统一出口。 */
    uint16_t value;         /* 复用的16位寄存器读回临时变量。 */

    /* 每次调用都统计尝试次数，并先撤销“初始化成功”标志。 */
    INA226_IncrementSaturated(&g_ina226_diagnostics.init_attempt_count);
    g_ina226_diagnostics.initialized = 0U;

    /* 清空本轮尚未重新验证的配置读回值，避免CLI显示旧成功现场。 */
    g_ina226_diagnostics.config_readback = 0U;
    g_ina226_diagnostics.calibration_readback = 0U;

    /* 第一步读取TI制造商ID，确认0x44地址上确实有预期厂商器件。 */
    status = INA226_ReadRegister(INA226_REG_MANUFACTURER_ID, &value);
    if (status != INA226_STATUS_OK) { goto init_failed; }
    g_ina226_diagnostics.manufacturer_id = value;

    /* 0x5449是ASCII意义上的TI固定标识；不匹配时停止后续配置。 */
    if (value != INA226_EXPECTED_MANUFACTURER)
    {
        status = INA226_STATUS_BAD_MANUFACTURER_ID;
        goto init_failed;
    }

    /* 第二步检查芯片型号；低4位修订号由掩码排除。 */
    status = INA226_ReadRegister(INA226_REG_DIE_ID, &value);
    if (status != INA226_STATUS_OK) { goto init_failed; }
    g_ina226_diagnostics.die_id = value;
    if ((value & INA226_EXPECTED_DIE_MASK) != INA226_EXPECTED_DIE)
    {
        status = INA226_STATUS_BAD_DIE_ID;
        goto init_failed;
    }

    /* 第三步配置平均次数、转换时间和连续转换模式。 */
    status = INA226_WriteRegister(INA226_REG_CONFIG,
                                  INA226_CONFIG_VALUE);
    if (status != INA226_STATUS_OK) { goto init_failed; }

    /* 第四步写校准系数，使电流寄存器的1bit等于25uA。 */
    status = INA226_WriteRegister(INA226_REG_CALIBRATION,
                                  INA226_CALIBRATION_VALUE);
    if (status != INA226_STATUS_OK) { goto init_failed; }

    /* 第五步回读配置，验证I2C写入确实落到芯片寄存器。 */
    status = INA226_ReadRegister(INA226_REG_CONFIG, &value);
    if (status != INA226_STATUS_OK) { goto init_failed; }
    g_ina226_diagnostics.config_readback = value;
    /*
     * INA226配置寄存器D14:D12是保留位。实测D14固定读回1，
     * 因此写0x02DF后合法回读是0x42DF，不能对保留位做严格比较。
     */
    if ((value & INA226_CONFIG_VERIFY_MASK) !=
        (INA226_CONFIG_VALUE & INA226_CONFIG_VERIFY_MASK))
    {
        status = INA226_STATUS_CONFIG_VERIFY_FAILED;
        goto init_failed;
    }

    /* 第六步回读校准值；该寄存器不含需要忽略的保留读回位。 */
    status = INA226_ReadRegister(INA226_REG_CALIBRATION, &value);
    if (status != INA226_STATUS_OK) { goto init_failed; }
    g_ina226_diagnostics.calibration_readback = value;
    if (value != INA226_CALIBRATION_VALUE)
    {
        status = INA226_STATUS_CALIBRATION_VERIFY_FAILED;
        goto init_failed;
    }

    /* 所有身份、写入和回读检查通过后，才允许置初始化成功标志。 */
    g_ina226_diagnostics.initialized = 1U;
    g_ina226_diagnostics.last_status = (uint8_t)INA226_STATUS_OK;
    INA226_IncrementSaturated(&g_ina226_diagnostics.init_ok_count);
    return INA226_STATUS_OK;

init_failed:
    /*
     * 所有失败路径汇合到这里，保留具体器件层状态。
     * initialized在函数开始已经清零，失败时不会残留旧的成功状态。
     */
    g_ina226_diagnostics.last_status = (uint8_t)status;
    return status;
}

/*
 * 连续读取分流电压、母线电压和电流，并完成定点换算。
 * 只有返回INA226_STATUS_OK时，measurement中的全部字段才是同次调用的新结果。
 */
INA226_Status_t INA226_ReadMeasurement(INA226_Measurement_t *measurement)
{
    INA226_Status_t status; /* 保存三个寄存器中当前一次读取的结果。 */
    uint16_t raw_shunt;     /* 分流电压寄存器的16位原始位型。 */
    uint16_t raw_bus;       /* 母线电压寄存器的16位无符号原始值。 */
    uint16_t raw_current;   /* 电流寄存器的16位原始补码位型。 */
    int64_t power_pW;       /* uA×uV得到pW；使用64位防止中间乘法溢出。 */

    /* 调用者必须提供结果保存地址；空指针不能写入。 */
    if (measurement == 0)
    {
        return INA226_STATUS_INVALID_ARGUMENT;
    }

    /* 依次读取三种物理量；任一步失败都不发布“部分更新”的测量结构。 */
    status = INA226_ReadRegister(INA226_REG_SHUNT_VOLTAGE, &raw_shunt);
    if (status != INA226_STATUS_OK) { goto read_failed; }

    status = INA226_ReadRegister(INA226_REG_BUS_VOLTAGE, &raw_bus);
    if (status != INA226_STATUS_OK) { goto read_failed; }

    status = INA226_ReadRegister(INA226_REG_CURRENT, &raw_current);
    if (status != INA226_STATUS_OK) { goto read_failed; }

    /* 分流电压和电流寄存器是二进制补码，强转int16_t恢复正负号。 */
    measurement->raw_shunt = (int16_t)raw_shunt;
    measurement->raw_bus = raw_bus;
    measurement->raw_current = (int16_t)raw_current;

    /* Shunt LSB=2.5µV，所以用nV保存可避免丢掉0.5µV。 */
    measurement->shunt_voltage_nV =
        (int32_t)measurement->raw_shunt * 2500L;

    /* Bus LSB=1.25mV=1250uV，母线电压寄存器为无符号数。 */
    measurement->bus_voltage_uV =
        (uint32_t)measurement->raw_bus * 1250UL;

    /* 校准寄存器已经把电流LSB定义为25uA/bit。 */
    measurement->current_uA =
        (int32_t)measurement->raw_current * INA226_CURRENT_LSB_UA;

    /* µA×µV=pW，除以1,000,000得到µW；符号保留充放电方向。 */
    power_pW = (int64_t)measurement->current_uA *
               (int64_t)measurement->bus_voltage_uV;
    measurement->power_uW = (int32_t)(power_pW / 1000000LL);

    /* 三个寄存器和全部换算成功后，才累计一次完整测量成功。 */
    g_ina226_diagnostics.last_status = (uint8_t)INA226_STATUS_OK;
    INA226_IncrementSaturated(&g_ina226_diagnostics.read_ok_count);
    return INA226_STATUS_OK;

read_failed:
    /*
     * 失败时不清空调用者原结构，也不增加成功数；
     * CurrentTask看到非OK返回值后不会发布该不完整结果。
     */
    g_ina226_diagnostics.last_status = (uint8_t)status;
    INA226_IncrementSaturated(&g_ina226_diagnostics.read_fail_count);
    return status;
}

/* 原子复制器件层诊断快照；空指针会被安全忽略。 */
void INA226_GetDiagnostics(INA226_Diagnostics_t *diagnostics)
{
    uint32_t primask; /* 保存复制前的PRIMASK，结束时恢复原中断状态。 */

    /* 没有输出地址时直接返回。 */
    if (diagnostics == 0)
    {
        return;
    }

    /* 结构体多字段复制期间短暂关中断，得到一致的诊断快照。 */
    primask = __get_PRIMASK();
    __disable_irq();
    *diagnostics = g_ina226_diagnostics;
    /* 只在进入前中断开启时恢复，不能擅自打开调用者已关闭的中断。 */
    if (primask == 0U)
    {
        __enable_irq();
    }
}
