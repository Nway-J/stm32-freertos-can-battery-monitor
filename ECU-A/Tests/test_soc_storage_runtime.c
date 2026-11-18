/* SOC双扇区运行逻辑主机测试：使用RAM模拟外部Flash。 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "app_soc_storage.h"

#define FAKE_FLASH_SIZE 0x4000U /* 覆盖SOC使用的0x2000和0x3000两个4KB扇区。 */

static uint8_t g_fake_flash[FAKE_FLASH_SIZE]; /* RAM模拟的NOR Flash。 */
static uint8_t g_partial_write_once;          /* 1=下一次写入只完成前半段。 */

uint8_t FlashAccess_Lock(void)
{
    /* 主机测试单线程运行，锁始终成功。 */
    return 1U;
}

void FlashAccess_Unlock(void)
{
}

void XM25QH32_ReadData(uint32_t addr, uint8_t *buffer, uint16_t len)
{
    /* 用memcpy模拟Flash连续读取，并防止测试越界。 */
    assert((addr + len) <= FAKE_FLASH_SIZE);
    (void)memcpy(buffer, &g_fake_flash[addr], len);
}

void XM25QH32_SectorErase(uint32_t addr)
{
    /* NOR Flash擦除后所有位恢复为1。 */
    assert((addr + 4096U) <= FAKE_FLASH_SIZE);
    (void)memset(&g_fake_flash[addr], 0xFF, 4096U);
}

void XM25QH32_Write_NoCheck(uint8_t *buffer,
                            uint32_t addr,
                            uint16_t len)
{
    uint16_t index;              /* 当前被编程的字节。 */
    uint16_t write_length = len; /* 可被故障注入缩短为半条记录。 */

    assert((addr + len) <= FAKE_FLASH_SIZE);
    if (g_partial_write_once != 0U)
    {
        g_partial_write_once = 0U;
        write_length = (uint16_t)(len / 2U);
    }

    /* NOR Flash编程只能把1写成0。 */
    for (index = 0U; index < write_length; index++)
    {
        g_fake_flash[addr + index] &= buffer[index];
    }
}

uint8_t Soc_GetSaveRequest(SocPersistentState_t *state)
{
    (void)state;
    return 0U;
}

void Soc_MarkPersisted(const SocPersistentState_t *saved, uint32_t now_ms)
{
    (void)saved;
    (void)now_ms;
}

static SocPersistentState_t MakeState(uint16_t soc_centi, uint32_t time_ms)
{
    SocPersistentState_t state; /* 由测试SOC比例构造一致的持久化状态。 */
    (void)memset(&state, 0, sizeof(state));
    state.remaining_uAs =
        (SOC_FULL_CHARGE_UAS * (int64_t)soc_centi) / 10000LL;
    state.rated_capacity_uAh = SOC_RATED_CAPACITY_UAH;
    state.timestamp_ms = time_ms;
    state.soc_centi_percent = soc_centi;
    return state;
}

static void ResetFlash(void)
{
    /* 每个场景从全擦除状态开始，并清除一次性故障注入。 */
    (void)memset(g_fake_flash, 0xFF, sizeof(g_fake_flash));
    g_partial_write_once = 0U;
}

static void TestNewestValidRecordAndCorruptionFallback(void)
{
    SocPersistentState_t first = MakeState(7000U, 100U);
    SocPersistentState_t second = MakeState(6900U, 200U);
    SocPersistentState_t restored;

    ResetFlash();
    SocStorage_Init();
    assert(SocStorage_Save(&first) == 1U);
    assert(SocStorage_Save(&second) == 1U);

    SocStorage_Init();
    assert(SocStorage_Load(&restored) == 1U);
    assert(restored.soc_centi_percent == 6900U);

    /* 破坏最新记录CRC后，重启扫描应回退到上一条有效记录。 */
    g_fake_flash[0x002000U + 32U + 31U] ^= 0x01U;
    SocStorage_Init();
    assert(SocStorage_Load(&restored) == 1U);
    assert(restored.soc_centi_percent == 7000U);
}

static void TestRolloverPreservesLatestState(void)
{
    SocPersistentState_t state;
    SocPersistentState_t restored;
    uint16_t index;

    ResetFlash();
    SocStorage_Init();

    /* 写满A扇区128条，再写一条触发擦除B并切换。 */
    for (index = 0U; index < SOC_STORAGE_RECORDS_PER_SECTOR; index++)
    {
        state = MakeState((uint16_t)(8000U - index), index);
        assert(SocStorage_Save(&state) == 1U);
    }

    state = MakeState(7000U, 1000U);
    assert(SocStorage_Save(&state) == 1U);

    SocStorage_Init();
    assert(SocStorage_Load(&restored) == 1U);
    assert(restored.soc_centi_percent == 7000U);
}

static void TestPartialWriteSkipsPoisonedSlot(void)
{
    SocPersistentState_t state;
    SocPersistentState_t restored;
    SocStorageDiagnostics_t diagnostics;

    ResetFlash();
    SocStorage_Init();
    state = MakeState(6000U, 1U);
    assert(SocStorage_Save(&state) == 1U);

    /* 模拟掉电造成半条记录，失败后next_index必须跳过污染槽位。 */
    g_partial_write_once = 1U;
    state = MakeState(5900U, 2U);
    assert(SocStorage_Save(&state) == 0U);
    SocStorage_GetDiagnostics(&diagnostics);
    assert(diagnostics.next_index == 2U);

    state = MakeState(5800U, 3U);
    assert(SocStorage_Save(&state) == 1U);
    SocStorage_Init();
    assert(SocStorage_Load(&restored) == 1U);
    assert(restored.soc_centi_percent == 5800U);
}

int main(void)
{
    TestNewestValidRecordAndCorruptionFallback();
    TestRolloverPreservesLatestState();
    TestPartialWriteSkipsPoisonedSlot();
    puts("SOC storage runtime tests passed");
    return 0;
}
