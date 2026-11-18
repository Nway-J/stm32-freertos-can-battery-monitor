/*
 * 主机侧测试：验证ECU-B对0x301 Alive Counter的首次同步、连续、回绕和跳号检测。
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "app_dash.h"

static uint32_t g_test_tick;

uint32_t GetTick(void)
{
    return g_test_tick;
}

void OLED_Clear(void) {}
void OLED_Refresh(void) {}
void OLED_ShowString(uint8_t x, uint8_t y, const char *text)
{
    (void)x;
    (void)y;
    (void)text;
}

static void Receive301(CAN_Frame_t *frame, uint8_t alive)
{
    /* 使用真实协议函数同时生成业务数据、Alive和CRC。 */
    BMS_PackVoltage(
        frame,
        3482U,
        40U,
        CHG_STATE_IDLE,
        alive);

    g_test_tick += 100U;
    Dash_UpdateData(frame);
}

int main(void)
{
    CAN_Frame_t frame = {0};

    Dash_Init();

    /* 第一帧只建立比较基准，任意初始值都不能报错。 */
    Receive301(&frame, 14U);
    assert(g_dash_data.last_301_alive == 14U);
    assert(g_dash_data.alive_301_error == 0U);
    assert(g_dash_data.alive_301_error_count == 0U);

    /* 14->15->0属于正常递增和四位计数器回绕。 */
    Receive301(&frame, 15U);
    Receive301(&frame, 0U);
    assert(g_dash_data.last_301_alive == 0U);
    assert(g_dash_data.alive_301_error == 0U);
    assert(g_dash_data.alive_301_error_count == 0U);

    /* 期待1却收到3，说明帧序号不连续。 */
    Receive301(&frame, 3U);
    assert(g_dash_data.last_301_alive == 3U);
    assert(g_dash_data.alive_301_error == 1U);
    assert(g_dash_data.alive_301_error_count == 1U);

    /* 后续3->4恢复连续，当前错误清除，历史累计次数保留。 */
    Receive301(&frame, 4U);
    assert(g_dash_data.last_301_alive == 4U);
    assert(g_dash_data.alive_301_error == 0U);
    assert(g_dash_data.alive_301_error_count == 1U);

    puts("dashboard 0x301 alive counter test passed");
    return 0;
}
