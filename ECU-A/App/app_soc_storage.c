/*
 * 文件名称：app_soc_storage.c
 *
 * 固定32字节记录布局：
 *   [0..1]   Magic "SO"
 *   [2]      格式版本
 *   [3]      有效标志
 *   [4..7]   记录序号
 *   [8..15]  剩余电荷量uA*s
 *   [16..17] SOC，单位0.01%
 *   [18..21] 额定容量uAh
 *   [22..25] 产生状态时的毫秒时间戳
 *   [26..29] 最近一次SOH实测容量uAh
 *   [30]     SOH有效标志
 *   [31]     前31字节的CRC8
 *
 * 所有多字节字段都显式按大端格式编码，不能直接把C结构体写入Flash。
 * 这样可以避免结构体填充、成员对齐和编译器差异改变掉电数据格式。
 */
#include "app_soc_storage.h"

#include <string.h>

/* Magic为ASCII 'S'、'O'，用来快速排除随机数据或其他模块的数据。 */
#define SOC_RECORD_MAGIC_0          ((uint8_t)0x53U)
#define SOC_RECORD_MAGIC_1          ((uint8_t)0x4FU)
/* 格式发生不兼容改变时应递增版本，防止旧固件误解码新记录。 */
#define SOC_RECORD_VERSION          ((uint8_t)0x01U)
/* CRC存放在最后一个字节，计算范围为record[0]到record[30]。 */
#define SOC_RECORD_CRC_OFFSET       31U

/* 以下偏移定义了持久化协议，不能随C结构体成员顺序隐式改变。 */
#define SOC_OFFSET_SEQUENCE         4U
#define SOC_OFFSET_REMAINING        8U
#define SOC_OFFSET_PERCENT          16U
#define SOC_OFFSET_CAPACITY         18U
#define SOC_OFFSET_TIMESTAMP        22U
#define SOC_OFFSET_SOH_CAPACITY     26U
#define SOC_OFFSET_SOH_VALID        30U

/* CRC-8/SAE-J1850：初值0xFF，多项式0x1D，结果异或0xFF。 */
static uint8_t SocStorage_CalculateCrc(const uint8_t *data,
                                       uint8_t length)
{
    uint8_t crc = 0xFFU;  /* CRC算法规定的初始值。 */
    uint8_t byte_index;   /* 当前处理的数据字节下标。 */
    uint8_t bit_index;    /* 当前字节内处理到的位下标。 */

    /* 每个输入字节先与CRC异或，再按最高位逐位移位8次。 */
    for (byte_index = 0U; byte_index < length; byte_index++)
    {
        crc ^= data[byte_index];
        for (bit_index = 0U; bit_index < 8U; bit_index++)
        {
            /* 最高位为1时，左移后与生成多项式0x1D异或。 */
            crc = ((crc & 0x80U) != 0U) ?
                (uint8_t)((crc << 1U) ^ 0x1DU) :
                (uint8_t)(crc << 1U);
        }
    }
    /* SAE-J1850规定输出前再异或0xFF。 */
    return (uint8_t)(crc ^ 0xFFU);
}

/* 将16位整数按高字节在前写入记录，避免依赖MCU端序。 */
static void SocStorage_WriteU16(uint8_t *data,
                                uint8_t offset,
                                uint16_t value)
{
    data[offset] = (uint8_t)(value >> 8U);
    data[offset + 1U] = (uint8_t)value;
}

/* 将32位整数按高字节在前写入记录。 */
static void SocStorage_WriteU32(uint8_t *data,
                                uint8_t offset,
                                uint32_t value)
{
    data[offset] = (uint8_t)(value >> 24U);
    data[offset + 1U] = (uint8_t)(value >> 16U);
    data[offset + 2U] = (uint8_t)(value >> 8U);
    data[offset + 3U] = (uint8_t)value;
}

/* 将64位整数按高字节在前逐字节写入记录。 */
static void SocStorage_WriteU64(uint8_t *data,
                                uint8_t offset,
                                uint64_t value)
{
    uint8_t index; /* 依次写入从bit63..56到bit7..0的8个字节。 */
    for (index = 0U; index < 8U; index++)
    {
        data[offset + index] =
            (uint8_t)(value >> (uint8_t)(56U - index * 8U));
    }
}

/* 从记录的大端字节序还原16位整数。 */
static uint16_t SocStorage_ReadU16(const uint8_t *data,
                                   uint8_t offset)
{
    return (uint16_t)(((uint16_t)data[offset] << 8U) |
                      (uint16_t)data[offset + 1U]);
}

/* 从记录的大端字节序还原32位整数。 */
static uint32_t SocStorage_ReadU32(const uint8_t *data,
                                   uint8_t offset)
{
    return ((uint32_t)data[offset] << 24U) |
           ((uint32_t)data[offset + 1U] << 16U) |
           ((uint32_t)data[offset + 2U] << 8U) |
           (uint32_t)data[offset + 3U];
}

/* 从记录的大端字节序还原64位整数。 */
static uint64_t SocStorage_ReadU64(const uint8_t *data,
                                   uint8_t offset)
{
    uint8_t index;        /* 当前读到的8字节成员下标。 */
    uint64_t value = 0ULL; /* 每读1字节，旧值左移8位后拼入新字节。 */
    for (index = 0U; index < 8U; index++)
    {
        value = (value << 8U) | (uint64_t)data[offset + index];
    }
    return value;
}

void SocStorage_EncodeRecord(uint8_t record[SOC_STORAGE_RECORD_SIZE],
                             uint32_t sequence,
                             const SocPersistentState_t *state)
{
    /*
     * 先全部填0，让当前未使用的[26..30]保留字节具有确定值，
     * 将来扩展格式时也能保持旧记录CRC计算一致。
     */
    (void)memset(record, 0, SOC_STORAGE_RECORD_SIZE);
    /* 写入记录身份、格式版本和有效标志。 */
    record[0] = SOC_RECORD_MAGIC_0;
    record[1] = SOC_RECORD_MAGIC_1;
    record[2] = SOC_RECORD_VERSION;
    record[3] = 1U;
    /* 序号用于跨双扇区判断哪条记录最新。 */
    SocStorage_WriteU32(record, SOC_OFFSET_SEQUENCE, sequence);
    /* 保存库仑积分的核心状态，重启后可从这里继续累计。 */
    SocStorage_WriteU64(record,
                        SOC_OFFSET_REMAINING,
                        (uint64_t)state->remaining_uAs);
    SocStorage_WriteU16(record,
                        SOC_OFFSET_PERCENT,
                        state->soc_centi_percent);
    SocStorage_WriteU32(record,
                        SOC_OFFSET_CAPACITY,
                        state->rated_capacity_uAh);
    SocStorage_WriteU32(record,
                        SOC_OFFSET_TIMESTAMP,
                        state->timestamp_ms);
    SocStorage_WriteU32(record,
                        SOC_OFFSET_SOH_CAPACITY,
                        state->learned_capacity_uAh);
    record[SOC_OFFSET_SOH_VALID] =
        (state->soh_valid != 0U) ? 1U : 0U;
    /* CRC必须最后计算，使它覆盖之前写入的全部31个字节。 */
    record[SOC_RECORD_CRC_OFFSET] =
        SocStorage_CalculateCrc(record, SOC_RECORD_CRC_OFFSET);
}

uint8_t SocStorage_DecodeRecord(const uint8_t record[SOC_STORAGE_RECORD_SIZE],
                                uint32_t *sequence,
                                SocPersistentState_t *state)
{
    uint64_t remaining; /* 先按无符号读取，便于做0~满电量范围检查。 */

    /* 防御空指针，避免异常调用破坏内存。 */
    if ((record == 0) || (sequence == 0) || (state == 0))
    {
        return 0U;
    }
    /* 身份、版本或有效标志不匹配时，该槽位不属于当前格式。 */
    if ((record[0] != SOC_RECORD_MAGIC_0) ||
        (record[1] != SOC_RECORD_MAGIC_1) ||
        (record[2] != SOC_RECORD_VERSION) ||
        (record[3] != 1U))
    {
        return 0U;
    }
    /* CRC不一致说明掉电、写入中断或数据损坏，整条记录拒绝使用。 */
    if (record[SOC_RECORD_CRC_OFFSET] !=
        SocStorage_CalculateCrc(record, SOC_RECORD_CRC_OFFSET))
    {
        return 0U;
    }

    /* CRC通过后才解码业务字段。 */
    remaining = SocStorage_ReadU64(record, SOC_OFFSET_REMAINING);
    state->soc_centi_percent =
        SocStorage_ReadU16(record, SOC_OFFSET_PERCENT);
    state->rated_capacity_uAh =
        SocStorage_ReadU32(record, SOC_OFFSET_CAPACITY);
    state->timestamp_ms =
        SocStorage_ReadU32(record, SOC_OFFSET_TIMESTAMP);
    state->learned_capacity_uAh =
        SocStorage_ReadU32(record, SOC_OFFSET_SOH_CAPACITY);
    state->soh_valid = record[SOC_OFFSET_SOH_VALID];

    /*
     * CRC只能发现数据变化，不能证明业务值合理，因此再做语义检查。
     * 额定容量不一致说明记录来自不同配置，当前固件不直接采用。
     */
    if ((remaining > (uint64_t)SOC_FULL_CHARGE_UAS) ||
        (state->soc_centi_percent > 10000U) ||
        (state->rated_capacity_uAh != SOC_RATED_CAPACITY_UAH) ||
        (state->soh_valid > 1U))
    {
        return 0U;
    }

    if (state->soh_valid == 0U)
    {
        state->learned_capacity_uAh = 0U;
    }

    /* 所有校验都通过后才向调用者提交状态和序号。 */
    state->remaining_uAs = (int64_t)remaining;
    *sequence = SocStorage_ReadU32(record, SOC_OFFSET_SEQUENCE);
    return 1U;
}

uint8_t SocStorage_RecordIsErased(
    const uint8_t record[SOC_STORAGE_RECORD_SIZE])
{
    uint8_t index; /* Flash擦除态每一位均为1，即每字节都是0xFF。 */
    for (index = 0U; index < SOC_STORAGE_RECORD_SIZE; index++)
    {
        if (record[index] != 0xFFU)
        {
            return 0U;
        }
    }
    return 1U;
}

uint8_t SocStorage_IsSequenceNewer(uint32_t candidate,
                                   uint32_t reference)
{
    /*
     * 转为有符号差值可正确处理32位序号在0xFFFFFFFF之后回绕到0的情况，
     * 前提是任意两条待比较记录的距离不超过2^31。
     */
    return (((int32_t)(candidate - reference)) > 0) ? 1U : 0U;
}

#ifndef SOC_STORAGE_CODEC_TEST

#include "app_flash_access.h"
#include "bsp_spi_flash.h"

/* 两个独立4KB扇区；双扇区切换可在擦除新扇区时保留上一份有效SOC。 */
#define SOC_SECTOR_A_ADDR ((uint32_t)0x002000UL)
#define SOC_SECTOR_B_ADDR ((uint32_t)0x003000UL)
/* 上电扫描尚未找到有效记录时的哨兵值。 */
#define SOC_NO_SECTOR     ((uint8_t)0xFFU)

/* 单个扇区扫描得到的追加写入位置和最新序号。 */
typedef struct
{
    uint16_t next_index;       /* 最后一个非空槽位之后的位置。 */
    uint32_t newest_sequence;  /* 本扇区内最新有效记录序号。 */
    uint8_t has_valid;         /* 1=本扇区至少存在一条有效记录。 */
} SocSectorScan_t;

static SocStorageDiagnostics_t g_soc_storage_diagnostics; /* 存储运行诊断。 */
static SocPersistentState_t g_soc_restored_state;          /* 上电扫描选出的最新状态副本。 */

/* 把逻辑扇区编号0/1映射为外部Flash实际起始地址。 */
static uint32_t SocStorage_GetSectorAddress(uint8_t sector)
{
    return (sector == 0U) ? SOC_SECTOR_A_ADDR : SOC_SECTOR_B_ADDR;
}

/* 写后校验使用的逐字节比较；完全相同才返回1。 */
static uint8_t SocStorage_BufferEquals(const uint8_t *left,
                                       const uint8_t *right,
                                       uint16_t length)
{
    uint16_t index; /* 当前比较的字节下标。 */
    for (index = 0U; index < length; index++)
    {
        if (left[index] != right[index])
        {
            return 0U;
        }
    }
    return 1U;
}

/* 擦除后逐槽读取，只有整个4KB的128条记录全部为0xFF才算成功。 */
static uint8_t SocStorage_SectorIsErased(uint32_t address)
{
    uint8_t record[SOC_STORAGE_RECORD_SIZE]; /* 单槽读取缓冲区。 */
    uint16_t index;                          /* 扫描的槽位编号。 */

    for (index = 0U; index < SOC_STORAGE_RECORDS_PER_SECTOR; index++)
    {
        XM25QH32_ReadData(
            address + (uint32_t)index * SOC_STORAGE_RECORD_SIZE,
            record,
            SOC_STORAGE_RECORD_SIZE);
        if (SocStorage_RecordIsErased(record) == 0U)
        {
            return 0U;
        }
    }
    return 1U;
}

static void SocStorage_ScanSector(uint8_t sector,
                                  SocSectorScan_t *scan,
                                  uint8_t *global_valid,
                                  uint32_t *global_sequence,
                                  SocPersistentState_t *global_state,
                                  uint8_t *global_sector)
{
    uint8_t record[SOC_STORAGE_RECORD_SIZE]; /* 当前槽位的原始32字节。 */
    SocPersistentState_t state;              /* 当前有效记录解码结果。 */
    uint32_t sequence;                       /* 当前记录序号。 */
    uint32_t base = SocStorage_GetSectorAddress(sector); /* 扇区首地址。 */
    uint16_t index;                          /* 当前槽位0~127。 */

    /* 每次扫描都从空结果开始。 */
    scan->next_index = 0U;
    scan->newest_sequence = 0U;
    scan->has_valid = 0U;

    for (index = 0U; index < SOC_STORAGE_RECORDS_PER_SECTOR; index++)
    {
        XM25QH32_ReadData(
            base + (uint32_t)index * SOC_STORAGE_RECORD_SIZE,
            record,
            SOC_STORAGE_RECORD_SIZE);

        /* 擦除槽位没有记录；继续扫描是为了兼容中间存在写失败空洞。 */
        if (SocStorage_RecordIsErased(record) != 0U)
        {
            continue;
        }

        /* 非空槽位不能再次NoCheck写入，下一位置至少要越过它。 */
        scan->next_index = (uint16_t)(index + 1U);
        /* 非空但解码失败的记录计入错误并跳过，不阻止扫描后续记录。 */
        if (SocStorage_DecodeRecord(record, &sequence, &state) == 0U)
        {
            g_soc_storage_diagnostics.crc_error_count++;
            continue;
        }

        g_soc_storage_diagnostics.scan_valid_count++;
        /* 更新本扇区自己的最新有效序号。 */
        if ((scan->has_valid == 0U) ||
            (SocStorage_IsSequenceNewer(sequence,
                                        scan->newest_sequence) != 0U))
        {
            scan->has_valid = 1U;
            scan->newest_sequence = sequence;
        }

        /* 在A、B两个扇区之间共同选出全局最新状态。 */
        if ((*global_valid == 0U) ||
            (SocStorage_IsSequenceNewer(sequence,
                                        *global_sequence) != 0U))
        {
            *global_valid = 1U;
            *global_sequence = sequence;
            *global_state = state;
            *global_sector = sector;
        }
    }
}

void SocStorage_Init(void)
{
    SocSectorScan_t scans[2];             /* A、B扇区各自的扫描结果。 */
    SocPersistentState_t newest_state;    /* 全局最新有效SOC。 */
    uint32_t newest_sequence = 0U;        /* 全局最新序号。 */
    uint8_t newest_sector = SOC_NO_SECTOR; /* 最新记录所在扇区。 */
    uint8_t valid = 0U;                   /* 是否发现过有效记录。 */

    /* 上电重新建立全部运行诊断和恢复缓存。 */
    (void)memset(&g_soc_storage_diagnostics,
                 0,
                 sizeof(g_soc_storage_diagnostics));
    (void)memset(&g_soc_restored_state, 0, sizeof(g_soc_restored_state));

    /* 扫描是一个完整Flash事务，防止其他访问在扫描中途插入。 */
    if (FlashAccess_Lock() == 0U)
    {
        g_soc_storage_diagnostics.write_fail_count++;
        return;
    }

    /* 扫描两个扇区后再释放Mutex。 */
    SocStorage_ScanSector(0U, &scans[0], &valid,
                          &newest_sequence, &newest_state, &newest_sector);
    SocStorage_ScanSector(1U, &scans[1], &valid,
                          &newest_sequence, &newest_state, &newest_sector);
    FlashAccess_Unlock();

    /* 有有效记录时，从它所在扇区的尾部继续追加。 */
    if (valid != 0U)
    {
        g_soc_restored_state = newest_state;
        g_soc_storage_diagnostics.restored_valid = 1U;
        g_soc_storage_diagnostics.active_sector = newest_sector;
        g_soc_storage_diagnostics.next_index = scans[newest_sector].next_index;
        g_soc_storage_diagnostics.last_sequence = newest_sequence;
    }
    else
    {
        /* 全新Flash默认从A扇区的首个可写槽位开始。 */
        g_soc_storage_diagnostics.active_sector = 0U;
        g_soc_storage_diagnostics.next_index = scans[0].next_index;
    }
}

uint8_t SocStorage_Load(SocPersistentState_t *state)
{
    /* 只有上电扫描得到有效恢复记录时才向SOC模块提供数据。 */
    if ((state == 0) ||
        (g_soc_storage_diagnostics.restored_valid == 0U))
    {
        return 0U;
    }
    /* 复制结构体，调用者不会持有本模块内部缓存地址。 */
    *state = g_soc_restored_state;
    return 1U;
}

uint8_t SocStorage_Save(const SocPersistentState_t *state)
{
    uint8_t record[SOC_STORAGE_RECORD_SIZE]; /* 待写入的编码记录。 */
    uint8_t verify[SOC_STORAGE_RECORD_SIZE]; /* 写后从Flash读回的内容。 */
    uint8_t target_sector;                   /* 本次实际写入的A/B扇区。 */
    uint16_t target_index;                   /* 本次实际写入的槽位。 */
    uint32_t target_address;                 /* 由扇区和槽位算出的Flash地址。 */
    uint32_t next_sequence;                  /* 本次记录应使用的新序号。 */
    uint32_t decoded_sequence;               /* 回读记录解码出的序号。 */
    SocPersistentState_t decoded_state;      /* 回读记录解码出的业务字段。 */

    /* 空状态不能保存。 */
    if (state == 0)
    {
        return 0U;
    }
    /* 锁覆盖“擦除/写入/回读/验证/元数据更新”的完整事务。 */
    if (FlashAccess_Lock() == 0U)
    {
        g_soc_storage_diagnostics.write_fail_count++;
        return 0U;
    }

    /* 默认在当前活动扇区的下一空槽追加，不覆盖已有记录。 */
    target_sector = g_soc_storage_diagnostics.active_sector;
    target_index = g_soc_storage_diagnostics.next_index;
    next_sequence = (g_soc_storage_diagnostics.restored_valid != 0U) ?
                    (g_soc_storage_diagnostics.last_sequence + 1U) : 1U;

    /* 当前扇区写满时切换到另一个扇区，并先擦除目标扇区。 */
    if (target_index >= SOC_STORAGE_RECORDS_PER_SECTOR)
    {
        target_sector = (target_sector == 0U) ? 1U : 0U;
        target_index = 0U;
        target_address = SocStorage_GetSectorAddress(target_sector);
        XM25QH32_SectorErase(target_address);
        g_soc_storage_diagnostics.erase_count++;
        /* 擦除后逐槽确认全0xFF，失败则保留旧扇区和旧有效记录。 */
        if (SocStorage_SectorIsErased(target_address) == 0U)
        {
            g_soc_storage_diagnostics.erase_fail_count++;
            g_soc_storage_diagnostics.write_fail_count++;
            FlashAccess_Unlock();
            return 0U;
        }
    }

    /* 编码后按“扇区基址 + 槽位*32”计算写入地址。 */
    SocStorage_EncodeRecord(record, next_sequence, state);
    target_address =
        SocStorage_GetSectorAddress(target_sector) +
        (uint32_t)target_index * SOC_STORAGE_RECORD_SIZE;
    /* 目标槽位已由扫描/擦除确认可写，因此使用NoCheck页写接口。 */
    XM25QH32_Write_NoCheck(record,
                           target_address,
                           SOC_STORAGE_RECORD_SIZE);
    /* 写后立即回读，不能只相信SPI函数已经返回。 */
    XM25QH32_ReadData(target_address,
                      verify,
                      SOC_STORAGE_RECORD_SIZE);

    /*
     * 三重验证：原始字节一致、记录可解码、序号与本次预期一致。
     * 任一失败都不能把该记录宣布为最新有效状态。
     */
    if ((SocStorage_BufferEquals(record,
                                 verify,
                                 SOC_STORAGE_RECORD_SIZE) == 0U) ||
        (SocStorage_DecodeRecord(verify,
                                 &decoded_sequence,
                                 &decoded_state) == 0U) ||
        (decoded_sequence != next_sequence))
    {
        g_soc_storage_diagnostics.write_fail_count++;

        /*
         * 当前扇区内写失败的槽位可能已经被部分编程，不能再假设它仍为
         * 全0xFF。跳过该槽位，避免后续NoCheck写入永远卡在同一位置。
         * 若失败发生在扇区切换期间，则保留旧扇区为活动扇区；下一次
         * 保存会重新擦除目标扇区，上一份有效SOC仍然存在。
         */
        if (target_sector == g_soc_storage_diagnostics.active_sector)
        {
            g_soc_storage_diagnostics.next_index =
                (uint16_t)(target_index + 1U);
        }
        FlashAccess_Unlock();
        return 0U;
    }

    /* 全部校验通过后，最后再提交活动扇区、索引和恢复缓存。 */
    g_soc_storage_diagnostics.active_sector = target_sector;
    g_soc_storage_diagnostics.next_index = (uint16_t)(target_index + 1U);
    g_soc_storage_diagnostics.last_sequence = next_sequence;
    g_soc_storage_diagnostics.restored_valid = 1U;
    g_soc_storage_diagnostics.write_ok_count++;
    g_soc_restored_state = *state;
    FlashAccess_Unlock();
    return 1U;
}

uint8_t SocStorage_ProcessPending(uint32_t now_ms)
{
    SocPersistentState_t state; /* 从app_soc复制出的不可变保存副本。 */

    /* 没有保存请求时立即返回，不访问Flash。 */
    if (Soc_GetSaveRequest(&state) == 0U)
    {
        return 0U;
    }
    /* 保存失败时不清除app_soc中的pending，允许以后再次尝试。 */
    if (SocStorage_Save(&state) == 0U)
    {
        return 0U;
    }
    /* 只有写入和回读验证成功，才更新SOC模块的已保存基准。 */
    Soc_MarkPersisted(&state, now_ms);
    return 1U;
}

void SocStorage_GetDiagnostics(SocStorageDiagnostics_t *diagnostics)
{
    /* CLI只获得副本，不能直接修改本模块内部计数。 */
    if (diagnostics != 0)
    {
        *diagnostics = g_soc_storage_diagnostics;
    }
}

#endif
