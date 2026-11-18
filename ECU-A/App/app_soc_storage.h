/*
 * 文件名称：app_soc_storage.h
 * 模块名称：SOC掉电持久化
 *
 * 模块职责：
 * 1. 把SocPersistentState_t编码成固定32字节、与编译器内存布局无关的记录；
 * 2. 上电扫描两个4KB扇区，找出序号最新且校验有效的SOC记录；
 * 3. 采用追加写入，当前扇区写满后擦除另一个扇区再切换；
 * 4. 每次写入后回读、逐字节比较并再次解码校验；
 * 5. 提供扫描、擦除和写入结果的诊断计数。
 *
 * 数据流：
 * app_soc产生保存请求 -> 本模块取得Flash Mutex -> 编码并写入
 * -> 回读校验 -> 通知app_soc更新“最近已保存”基准。
 *
 * 模块边界：
 * 本模块不计算SOC、不采样电流、不决定故障，也不直接打印CLI文本。
 */
#ifndef APP_SOC_STORAGE_H
#define APP_SOC_STORAGE_H

#include <stdint.h>

#include "app_soc.h"

/* 每条记录固定32字节，便于计算地址和独立做CRC校验。 */
#define SOC_STORAGE_RECORD_SIZE        32U

/* 外部Flash每扇区4KB，因此4096 / 32 = 128条记录。 */
#define SOC_STORAGE_RECORDS_PER_SECTOR 128U

/* 供CLI和调试器查看的SOC存储运行状态。 */
typedef struct
{
    uint32_t scan_valid_count; /* 上电扫描时通过格式、CRC和范围检查的记录数。 */
    uint32_t crc_error_count;  /* 扫描到非空但无法解码的记录数。 */
    uint32_t write_ok_count;   /* 写入、回读并校验成功的累计次数。 */
    uint32_t write_fail_count; /* 获取锁、写入或写后校验失败的累计次数。 */
    uint32_t erase_count;      /* 因扇区切换而发起擦除的累计次数。 */
    uint32_t erase_fail_count; /* 擦除后检查仍存在非0xFF数据的次数。 */
    uint32_t last_sequence;    /* 当前最新有效记录的单调递增序号。 */
    uint16_t next_index;       /* 活动扇区下一条记录的槽位索引0~128。 */
    uint8_t active_sector;     /* 当前追加写入扇区：0=A，1=B。 */
    uint8_t restored_valid;    /* 1=上电扫描找到可恢复的有效记录。 */
} SocStorageDiagnostics_t;

/* 把状态按固定大端字节序编码为32字节，并在最后1字节写CRC8。 */
void SocStorage_EncodeRecord(uint8_t record[SOC_STORAGE_RECORD_SIZE],
                             uint32_t sequence,
                             const SocPersistentState_t *state);

/* 校验并解码记录；格式、CRC或数据范围错误返回0。 */
uint8_t SocStorage_DecodeRecord(const uint8_t record[SOC_STORAGE_RECORD_SIZE],
                                uint32_t *sequence,
                                SocPersistentState_t *state);

/* 检查32字节是否全为0xFF；全0xFF表示该Flash槽位从未写入。 */
uint8_t SocStorage_RecordIsErased(
    const uint8_t record[SOC_STORAGE_RECORD_SIZE]);

/* 使用32位回绕安全比较判断candidate是否比reference更新。 */
uint8_t SocStorage_IsSequenceNewer(uint32_t candidate,
                                   uint32_t reference);

/* 上电扫描双扇区，建立恢复状态、活动扇区和下一写入位置。 */
void SocStorage_Init(void);

/* 复制上电扫描得到的最新状态；没有有效记录时返回0。 */
uint8_t SocStorage_Load(SocPersistentState_t *state);

/* 同步保存一份状态并完成回读校验；成功返回1。 */
uint8_t SocStorage_Save(const SocPersistentState_t *state);

/* 若app_soc存在保存请求则执行保存；成功写入并确认后返回1。 */
uint8_t SocStorage_ProcessPending(uint32_t now_ms);

/* 复制当前存储诊断信息。 */
void SocStorage_GetDiagnostics(SocStorageDiagnostics_t *diagnostics);

#endif
