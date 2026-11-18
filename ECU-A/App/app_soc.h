/*
 * 文件名称：app_soc.h
 * 模块名称：SOC估算服务
 *
 * 模块职责：
 * 1. 没有掉电记录时，根据首次有效电池电压建立SOC初值；
 * 2. 有掉电记录时，从已校验的记录恢复剩余电量；
 * 3. 根据CurrentTask提供的电流和时间戳进行库仑积分；
 * 4. 发布一份可被CAN、CLI和存储路径读取的一致SOC快照；
 * 5. 判断何时需要请求低优先级任务保存SOC。
 *
 * 数据方向约定：
 *   正电流 = 电池正在放电，积分后剩余电量减少；
 *   负电流 = 电池正在充电，积分后剩余电量增加。
 *
 * 模块边界：
 * 本模块只管理RAM中的SOC状态，不直接读取ADC/INA226，不直接访问
 * SPI Flash，也不负责CAN发送或OLED显示。Flash持久化由
 * app_soc_storage模块完成。
 */
#ifndef APP_SOC_H
#define APP_SOC_H

#include <stdint.h>

/* 电池额定容量：2000mAh = 2,000,000uAh。 */
#define SOC_RATED_CAPACITY_UAH       ((uint32_t)2000000UL)

/*
 * 满电对应的电荷量，单位uA*s。
 * 2,000,000uAh * 3600s/h = 7,200,000,000uA*s。
 * 使用int64_t是因为该数值已经超过32位有符号整数范围。
 */
#define SOC_FULL_CHARGE_UAS          ((int64_t)7200000000LL)

/* 绝对值小于2mA的电流按0处理，避免零点偏移被长期积分成虚假电量。 */
#define SOC_CURRENT_DEADBAND_UA      ((int32_t)2000L)

/* 相邻电流样本超过100ms时不积分，防止把长时间缺失误认为电流一直不变。 */
#define SOC_MAX_INTEGRATION_GAP_MS   ((uint32_t)100UL)

/* 自动SOH学习的固定板级验收条件。 */
#define SOH_FULL_VOLTAGE_MV          ((uint16_t)4180U)
#define SOH_FULL_CURRENT_LIMIT_UA    ((int32_t)100000L)
#define SOH_FULL_CONFIRM_MS          ((uint32_t)60000UL)
#define SOH_EMPTY_VOLTAGE_MV         ((uint16_t)3000U)
#define SOH_EMPTY_CONFIRM_MS         ((uint32_t)5000UL)

typedef enum
{
    SOC_INIT_SOURCE_NONE = 0,     /* 尚未获得可信SOC初值。 */
    SOC_INIT_SOURCE_VOLTAGE = 1,  /* 由首次有效电压粗略估算初值。 */
    SOC_INIT_SOURCE_NVM = 2       /* 由外部Flash中通过校验的记录恢复。 */
} SocInitSource_t;

typedef enum
{
    SOH_STATE_WAIT_FULL = 0, /* 等待满充条件连续满足60秒。 */
    SOH_STATE_LEARNING = 1   /* 从满充起点累计正向放电量。 */
} SohState_t;

/*
 * 交给持久化模块保存的最小状态副本。
 * 它不包含运行计数等诊断量，避免无关字段占用Flash并增加写次数。
 */
typedef struct
{
    int64_t remaining_uAs;       /* 剩余电荷量，单位uA*s，范围0~满电电荷量。 */
    uint32_t rated_capacity_uAh; /* 保存时所采用的额定容量，单位uAh。 */
    uint32_t timestamp_ms;       /* 产生这份SOC状态时的系统毫秒时间。 */
    uint16_t soc_centi_percent;  /* SOC百分数的百分之一：10000表示100.00%。 */
    uint32_t learned_capacity_uAh; /* 最近一次完整放电实测容量。 */
    uint8_t soh_valid;           /* 1=已有可恢复的SOH学习结果。 */
} SocPersistentState_t;

/* 供CAN、CLI和诊断读取的SOC运行快照。 */
typedef struct
{
    uint32_t sequence;           /* 状态更新序号；0表示还没有发布有效SOC。 */
    uint32_t timestamp_ms;       /* 最近一次初始化或电流处理的时间戳。 */
    int64_t remaining_uAs;       /* 当前估算的剩余电荷量，单位uA*s。 */
    uint32_t rated_capacity_uAh; /* 当前算法使用的额定容量，单位uAh。 */
    uint32_t integration_count;  /* 成功完成库仑积分的累计次数，饱和不回绕。 */
    uint32_t gap_count;          /* 因时间间隔异常而跳过积分的累计次数。 */
    uint16_t soc_centi_percent;  /* 0~10000，对应0.00%~100.00%。 */
    int64_t soh_learning_uAs;    /* 本次学习已累计的正向放电量。 */
    uint32_t soh_capacity_uAh;   /* 最近一次有效实测容量。 */
    uint32_t soh_full_condition_ms; /* 当前满充候选条件已持续时间。 */
    uint16_t soh_centi_percent;  /* SOH百分数的百分之一。 */
    uint8_t valid;               /* 1=已有可信初值，可以积分和对外发布。 */
    uint8_t init_source;         /* SocInitSource_t，记录SOC初值来源。 */
    uint8_t save_pending;        /* 1=已满足保存策略，等待存储任务持久化。 */
    uint8_t soh_state;           /* SohState_t。 */
    uint8_t soh_valid;           /* 1=最近一次SOH学习结果有效。 */
} SocSnapshot_t;

/* 清空运行状态，等待电压初值或有效NVM记录。 */
void Soc_InitEmpty(void);

/* 使用已由存储模块校验过的记录恢复SOC；stored为NULL时退化为空初始化。 */
void Soc_InitFromStored(const SocPersistentState_t *stored,
                        uint32_t now_ms);

/*
 * 尝试用电池电压建立SOC初值。
 * 返回1表示本次成功初始化；返回0表示SOC已有初值，没有重复覆盖。
 */
uint8_t Soc_TryInitializeFromVoltage(uint16_t cell_mv,
                                     uint32_t now_ms);

/*
 * 使用同一轮电流、最新电压和时间戳更新SOC/SOH。
 * voltage_valid已由CurrentTask合并了电压字段有效性和快照新鲜度。
 */
void Soc_UpdateCurrent(int32_t current_uA,
                       uint16_t cell_mv,
                       uint8_t voltage_valid,
                       uint32_t timestamp_ms);

/* 复制当前有效快照；成功返回1，参数为空或SOC未初始化返回0。 */
uint8_t Soc_GetSnapshot(SocSnapshot_t *snapshot);

/* 若需要保存，则复制持久化状态并返回1；当前无需保存时返回0。 */
uint8_t Soc_GetSaveRequest(SocPersistentState_t *state);

/*
 * 存储层确认写入并校验成功后调用，用于更新“最近已保存状态”。
 * saved必须是刚刚实际写入成功的那份副本，而不能临时重读最新SOC。
 */
void Soc_MarkPersisted(const SocPersistentState_t *saved,
                       uint32_t now_ms);

#endif
