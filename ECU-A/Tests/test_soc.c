/*
 * SOC估算器主机单元测试。
 * 覆盖电压初值、充放电方向、死区、数据缺口、Tick回绕、上下限和保存请求。
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "app_soc.h"

/* 读取一份必须有效的SOC快照，减少各测试重复的返回值检查。 */
static SocSnapshot_t GetSoc(void)
{
    SocSnapshot_t snapshot;
    assert(Soc_GetSnapshot(&snapshot) == 1U);
    return snapshot;
}

/* 普通SOC测试不关心SOH时，提供一份有效的3.60V电压。 */
static void UpdateCurrent(int32_t current_uA,
                          uint32_t timestamp_ms)
{
    Soc_UpdateCurrent(current_uA, 3600U, 1U, timestamp_ms);
}

/*
 * 连续提交等间隔恒定电流样本。
 * 第一次调用只建立梯形积分起点，随后sample_count次调用真正积分。
 */
static void RunConstantCurrent(int32_t current_uA,
                               uint32_t start_ms,
                               uint32_t interval_ms,
                               uint32_t sample_count)
{
    uint32_t index;                    /* 已提交的积分样本数。 */
    uint32_t timestamp_ms = start_ms;  /* 当前样本时间戳。 */

    UpdateCurrent(current_uA, timestamp_ms);
    for (index = 0U; index < sample_count; index++)
    {
        timestamp_ms += interval_ms;
        UpdateCurrent(current_uA, timestamp_ms);
    }
}

static void TestVoltageInitialization(void)
{
    SocSnapshot_t snapshot; /* 用于检查3.05V、3.60V和4.15V三个初值点。 */

    Soc_InitEmpty();
    assert(Soc_GetSnapshot(&snapshot) == 0U);

    assert(Soc_TryInitializeFromVoltage(3050U, 10U) == 1U);
    snapshot = GetSoc();
    assert(snapshot.valid == 1U);
    assert(snapshot.init_source == SOC_INIT_SOURCE_VOLTAGE);
    assert(snapshot.soc_centi_percent == 0U);

    Soc_InitEmpty();
    assert(Soc_TryInitializeFromVoltage(3600U, 20U) == 1U);
    snapshot = GetSoc();
    assert(snapshot.soc_centi_percent == 5000U);

    Soc_InitEmpty();
    assert(Soc_TryInitializeFromVoltage(4150U, 30U) == 1U);
    snapshot = GetSoc();
    assert(snapshot.soc_centi_percent == 10000U);
}

static void TestPositiveCurrentDischarges(void)
{
    SocPersistentState_t stored; /* 构造100%满电的NVM恢复状态。 */
    SocSnapshot_t snapshot;      /* 800mA放电15分钟后的结果。 */

    stored.remaining_uAs = SOC_FULL_CHARGE_UAS;
    stored.soc_centi_percent = 10000U;
    stored.rated_capacity_uAh = SOC_RATED_CAPACITY_UAH;
    stored.timestamp_ms = 0U;

    Soc_InitFromStored(&stored, 0U);
    RunConstantCurrent(800000L, 0U, 100U, 9000U);
    snapshot = GetSoc();
    assert(snapshot.soc_centi_percent == 9000U);
    assert(snapshot.integration_count == 9000U);
}

static void TestNegativeCurrentCharges(void)
{
    SocPersistentState_t stored; /* 构造50%电量起点。 */
    SocSnapshot_t snapshot;      /* -800mA充电15分钟后的结果。 */

    stored.remaining_uAs = SOC_FULL_CHARGE_UAS / 2LL;
    stored.soc_centi_percent = 5000U;
    stored.rated_capacity_uAh = SOC_RATED_CAPACITY_UAH;
    stored.timestamp_ms = 0U;

    Soc_InitFromStored(&stored, 0U);
    RunConstantCurrent(-800000L, 0U, 100U, 9000U);
    snapshot = GetSoc();
    assert(snapshot.soc_centi_percent == 6000U);
}

static void TestDeadbandAndGap(void)
{
    SocPersistentState_t stored; /* 构造50%电量起点。 */
    SocSnapshot_t before;        /* 操作前的对照快照。 */
    SocSnapshot_t after;         /* 死区或超时缺口处理后的快照。 */

    stored.remaining_uAs = SOC_FULL_CHARGE_UAS / 2LL;
    stored.soc_centi_percent = 5000U;
    stored.rated_capacity_uAh = SOC_RATED_CAPACITY_UAH;
    stored.timestamp_ms = 0U;

    Soc_InitFromStored(&stored, 0U);
    UpdateCurrent(1999L, 10U);
    before = GetSoc();
    UpdateCurrent(1999L, 110U);
    after = GetSoc();
    assert(after.remaining_uAs == before.remaining_uAs);

    UpdateCurrent(800000L, 111U);
    before = GetSoc();
    UpdateCurrent(800000L, 212U);
    after = GetSoc();
    assert(after.remaining_uAs == before.remaining_uAs);
    assert(after.gap_count == 1U);
}

static void TestTimestampWrapAndSaturation(void)
{
    SocPersistentState_t stored; /* 分别构造接近0%和100%的边界状态。 */
    SocSnapshot_t snapshot;      /* 检查回绕积分和上下限钳位。 */

    stored.remaining_uAs = 1000LL;
    stored.soc_centi_percent = 0U;
    stored.rated_capacity_uAh = SOC_RATED_CAPACITY_UAH;
    stored.timestamp_ms = 0U;

    Soc_InitFromStored(&stored, 0U);
    UpdateCurrent(800000L, UINT32_MAX - 49U);
    UpdateCurrent(800000L, 50U);
    snapshot = GetSoc();
    assert(snapshot.gap_count == 0U);
    assert(snapshot.remaining_uAs == 0LL);
    assert(snapshot.soc_centi_percent == 0U);

    stored.remaining_uAs = SOC_FULL_CHARGE_UAS - 1000LL;
    stored.soc_centi_percent = 10000U;
    Soc_InitFromStored(&stored, 0U);
    UpdateCurrent(-800000L, 100U);
    UpdateCurrent(-800000L, 200U);
    snapshot = GetSoc();
    assert(snapshot.remaining_uAs == SOC_FULL_CHARGE_UAS);
    assert(snapshot.soc_centi_percent == 10000U);
}

static void TestPersistenceRequest(void)
{
    SocPersistentState_t stored;  /* 最近一次已持久化的100%状态。 */
    SocPersistentState_t request; /* 满足策略后复制出的保存请求。 */

    stored.remaining_uAs = SOC_FULL_CHARGE_UAS;
    stored.soc_centi_percent = 10000U;
    stored.rated_capacity_uAh = SOC_RATED_CAPACITY_UAH;
    stored.timestamp_ms = 0U;

    Soc_InitFromStored(&stored, 0U);
    Soc_MarkPersisted(&stored, 0U);
    assert(Soc_GetSaveRequest(&request) == 0U);

    RunConstantCurrent(800000L, 0U, 100U, 900U);
    assert(Soc_GetSaveRequest(&request) == 1U);
    assert(request.soc_centi_percent == 9900U);

    Soc_MarkPersisted(&request, 90000U);
    assert(Soc_GetSaveRequest(&request) == 0U);
}

static void TestAutomaticSohLearning(void)
{
    SocPersistentState_t stored;
    SocPersistentState_t request;
    SocSnapshot_t snapshot;
    uint32_t timestamp_ms;
    uint32_t index;

    (void)memset(&stored, 0, sizeof(stored));
    stored.remaining_uAs = SOC_FULL_CHARGE_UAS;
    stored.soc_centi_percent = 10000U;
    stored.rated_capacity_uAh = SOC_RATED_CAPACITY_UAH;

    Soc_InitFromStored(&stored, 0U);
    Soc_MarkPersisted(&stored, 0U);

    /* 满充条件连续59.99秒时仍然只能等待。 */
    timestamp_ms = 0U;
    Soc_UpdateCurrent(0L, 4180U, 1U, timestamp_ms);
    for (index = 0U; index < 5999U; index++)
    {
        timestamp_ms += 10U;
        Soc_UpdateCurrent(0L, 4180U, 1U, timestamp_ms);
    }
    snapshot = GetSoc();
    assert(snapshot.soh_state == SOH_STATE_WAIT_FULL);
    assert(snapshot.soh_valid == 0U);

    /* 达到60秒后自动进入学习，本次容量从0开始。 */
    timestamp_ms += 10U;
    Soc_UpdateCurrent(0L, 4180U, 1U, timestamp_ms);
    snapshot = GetSoc();
    assert(snapshot.soh_state == SOH_STATE_LEARNING);
    assert(snapshot.soh_learning_uAs == 0LL);

    /* 1A放电360秒；正向电流必须被累加。 */
    for (index = 0U; index < 3600U; index++)
    {
        timestamp_ms += 100U;
        Soc_UpdateCurrent(1000000L, 3800U, 1U, timestamp_ms);
    }
    snapshot = GetSoc();
    assert(snapshot.soh_learning_uAs > 359000000LL);
    assert(snapshot.soh_learning_uAs < 361000000LL);

    /* 低压不足5秒不能结束。 */
    for (index = 0U; index < 50U; index++)
    {
        timestamp_ms += 100U;
        Soc_UpdateCurrent(1000000L, 3000U, 1U, timestamp_ms);
    }
    snapshot = GetSoc();
    assert(snapshot.soh_state == SOH_STATE_LEARNING);

    /* 低压达到5秒后完成，结果有效并强制请求保存。 */
    timestamp_ms += 100U;
    Soc_UpdateCurrent(1000000L, 3000U, 1U, timestamp_ms);
    snapshot = GetSoc();
    assert(snapshot.soh_state == SOH_STATE_WAIT_FULL);
    assert(snapshot.soh_valid == 1U);
    assert(snapshot.soh_capacity_uAh > 100000U);
    assert(snapshot.soh_capacity_uAh < 103000U);
    assert(snapshot.soh_centi_percent > 500U);
    assert(snapshot.soh_centi_percent < 520U);
    assert(Soc_GetSaveRequest(&request) == 1U);
    assert(request.soh_valid == 1U);
    assert(request.learned_capacity_uAh == snapshot.soh_capacity_uAh);
}

static void TestFullConfirmationCalibratesSoc(void)
{
    SocPersistentState_t stored;
    SocPersistentState_t request;
    SocSnapshot_t snapshot;
    uint32_t timestamp_ms = 0U;
    uint32_t index;

    (void)memset(&stored, 0, sizeof(stored));
    stored.remaining_uAs = SOC_FULL_CHARGE_UAS / 2LL;
    stored.soc_centi_percent = 5000U;
    stored.rated_capacity_uAh = SOC_RATED_CAPACITY_UAH;

    Soc_InitFromStored(&stored, 0U);
    Soc_MarkPersisted(&stored, 0U);

    /*
     * 当前充电模块充满后INA226仍保持约-170mA，因此满充确认
     * 不能依赖小电流条件，只能使用持续高电压。
     */
    Soc_UpdateCurrent(-170000L, 4180U, 1U, timestamp_ms);
    for (index = 0U; index < 6000U; index++)
    {
        timestamp_ms += 10U;
        Soc_UpdateCurrent(-170000L, 4180U, 1U, timestamp_ms);
    }

    snapshot = GetSoc();
    assert(snapshot.soh_state == SOH_STATE_LEARNING);
    assert(snapshot.remaining_uAs == SOC_FULL_CHARGE_UAS);
    assert(snapshot.soc_centi_percent == 10000U);
    assert(snapshot.save_pending == 1U);
    assert(Soc_GetSaveRequest(&request) == 1U);
    assert(request.remaining_uAs == SOC_FULL_CHARGE_UAS);
    assert(request.soc_centi_percent == 10000U);
}

static void TestSohSaveRequestSurvivesOlderWrite(void)
{
    SocPersistentState_t old_saved;
    SocPersistentState_t pending;
    uint32_t timestamp_ms = 0U;
    uint32_t index;

    (void)memset(&old_saved, 0, sizeof(old_saved));
    old_saved.remaining_uAs = SOC_FULL_CHARGE_UAS;
    old_saved.soc_centi_percent = 10000U;
    old_saved.rated_capacity_uAh = SOC_RATED_CAPACITY_UAH;

    Soc_InitFromStored(&old_saved, 0U);
    Soc_MarkPersisted(&old_saved, 0U);

    Soc_UpdateCurrent(0L, 4180U, 1U, timestamp_ms);
    for (index = 0U; index < 6000U; index++)
    {
        timestamp_ms += 10U;
        Soc_UpdateCurrent(0L, 4180U, 1U, timestamp_ms);
    }

    for (index = 0U; index < 51U; index++)
    {
        timestamp_ms += 100U;
        Soc_UpdateCurrent(0L, 3000U, 1U, timestamp_ms);
    }
    assert(Soc_GetSaveRequest(&pending) == 1U);
    assert(pending.soh_valid == 1U);

    /* 模拟Flash此时才确认更早的无SOH副本写入成功。 */
    Soc_MarkPersisted(&old_saved, timestamp_ms);
    assert(Soc_GetSaveRequest(&pending) == 1U);
    assert(pending.soh_valid == 1U);
}

int main(void)
{
    TestVoltageInitialization();
    TestPositiveCurrentDischarges();
    TestNegativeCurrentCharges();
    TestDeadbandAndGap();
    TestTimestampWrapAndSaturation();
    TestPersistenceRequest();
    TestFullConfirmationCalibratesSoc();
    TestAutomaticSohLearning();
    TestSohSaveRequestSurvivesOlderWrite();
    puts("SOC estimator tests passed");
    return 0;
}
