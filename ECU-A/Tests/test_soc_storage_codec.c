/*
 * SOC 32字节记录编解码主机测试。
 * 只验证固定格式、CRC、业务范围和序号回绕，不访问模拟或真实Flash。
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "app_soc_storage.h"

static void TestRecordRoundTrip(void)
{
    uint8_t record[SOC_STORAGE_RECORD_SIZE]; /* 编码后的32字节。 */
    SocPersistentState_t input;              /* 编码前的业务状态。 */
    SocPersistentState_t output;             /* 解码恢复出的业务状态。 */
    uint32_t sequence;                       /* 解码恢复出的记录序号。 */

    input.remaining_uAs = 3600000000LL;
    input.rated_capacity_uAh = SOC_RATED_CAPACITY_UAH;
    input.timestamp_ms = 123456U;
    input.soc_centi_percent = 5000U;
    input.learned_capacity_uAh = 1760000U;
    input.soh_valid = 1U;

    SocStorage_EncodeRecord(record, 0x12345678UL, &input);

    assert(record[0] == 0x53U);
    assert(record[1] == 0x4FU);
    assert(record[2] == 0x01U);
    assert(record[26] == 0x00U);
    assert(record[27] == 0x1AU);
    assert(record[28] == 0xDBU);
    assert(record[29] == 0x00U);
    assert(record[30] == 1U);

    assert(SocStorage_DecodeRecord(
               record,
               &sequence,
               &output) == 1U);
    assert(sequence == 0x12345678UL);
    assert(output.remaining_uAs == input.remaining_uAs);
    assert(output.rated_capacity_uAh == input.rated_capacity_uAh);
    assert(output.timestamp_ms == input.timestamp_ms);
    assert(output.soc_centi_percent == input.soc_centi_percent);
    assert(output.learned_capacity_uAh == input.learned_capacity_uAh);
    assert(output.soh_valid == 1U);
}

static void TestCorruptionAndErasedRecordRejected(void)
{
    uint8_t record[SOC_STORAGE_RECORD_SIZE]; /* 被故意破坏或填0xFF的记录。 */
    SocPersistentState_t state;              /* 编解码业务状态。 */
    uint32_t sequence;                       /* 解码输出序号。 */

    state.remaining_uAs = 1000000LL;
    state.rated_capacity_uAh = SOC_RATED_CAPACITY_UAH;
    state.timestamp_ms = 99U;
    state.soc_centi_percent = 1U;
    state.learned_capacity_uAh = 0U;
    state.soh_valid = 0U;

    SocStorage_EncodeRecord(record, 7U, &state);
    /* 翻转剩余电量字段中的1bit，CRC必须拒绝该记录。 */
    record[8] ^= 0x01U;
    assert(SocStorage_DecodeRecord(record, &sequence, &state) == 0U);

    (void)memset(record, 0xFF, sizeof(record));
    assert(SocStorage_RecordIsErased(record) == 1U);
    assert(SocStorage_DecodeRecord(record, &sequence, &state) == 0U);
}

static void TestInvalidPhysicalRangeRejected(void)
{
    uint8_t record[SOC_STORAGE_RECORD_SIZE];
    SocPersistentState_t state;
    uint32_t sequence;

    /* 即使CRC正确，超过额定满电量的业务值也必须拒绝。 */
    state.remaining_uAs = SOC_FULL_CHARGE_UAS + 1LL;
    state.rated_capacity_uAh = SOC_RATED_CAPACITY_UAH;
    state.timestamp_ms = 0U;
    state.soc_centi_percent = 10000U;
    state.learned_capacity_uAh = 0U;
    state.soh_valid = 0U;
    SocStorage_EncodeRecord(record, 1U, &state);
    assert(SocStorage_DecodeRecord(record, &sequence, &state) == 0U);
}

static void TestOldRecordRestoresWithoutSoh(void)
{
    uint8_t record[SOC_STORAGE_RECORD_SIZE];
    SocPersistentState_t state;
    uint32_t sequence;

    state.remaining_uAs = SOC_FULL_CHARGE_UAS / 2LL;
    state.rated_capacity_uAh = SOC_RATED_CAPACITY_UAH;
    state.timestamp_ms = 10U;
    state.soc_centi_percent = 5000U;
    state.learned_capacity_uAh = 0U;
    state.soh_valid = 0U;

    SocStorage_EncodeRecord(record, 9U, &state);
    assert(record[26] == 0U);
    assert(record[27] == 0U);
    assert(record[28] == 0U);
    assert(record[29] == 0U);
    assert(record[30] == 0U);
    assert(SocStorage_DecodeRecord(record, &sequence, &state) == 1U);
    assert(sequence == 9U);
    assert(state.soh_valid == 0U);
    assert(state.learned_capacity_uAh == 0U);
}

static void TestSequenceWrapComparison(void)
{
    /* 验证普通递增、相等和0xFFFFFFFF到0的32位回绕。 */
    assert(SocStorage_IsSequenceNewer(11U, 10U) == 1U);
    assert(SocStorage_IsSequenceNewer(10U, 10U) == 0U);
    assert(SocStorage_IsSequenceNewer(0U, 0xFFFFFFFFUL) == 1U);
    assert(SocStorage_IsSequenceNewer(0xFFFFFFFFUL, 0U) == 0U);
}

int main(void)
{
    TestRecordRoundTrip();
    TestCorruptionAndErasedRecordRejected();
    TestInvalidPhysicalRangeRejected();
    TestOldRecordRestoresWithoutSoh();
    TestSequenceWrapComparison();
    puts("SOC storage codec tests passed");
    return 0;
}
