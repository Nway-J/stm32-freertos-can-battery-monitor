/*
 * 文件名称：test_dash_comm_timeout.c
 *
 * 模块作用：
 * 验证ECU-B对0x301、0x302、0x303和0x304的独立通信超时与OLED降级显示。
 *
 * 测试重点：
 * 1. 三类报文分别使用自己的最后有效接收时间；
 * 2. 某一类报文到达不能掩盖另一类报文丢失；
 * 3. 单类报文丢失只使对应数据降级显示；
 * 4. 所有BMS报文都丢失时显示总CAN中断。
 */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "app_dash.h"


static uint32_t g_test_tick;
static char g_oled_lines[8][32];


uint32_t GetTick(void)
{
    return g_test_tick;
}


void OLED_Clear(void)
{
    memset(g_oled_lines, 0, sizeof(g_oled_lines));
}


void OLED_Refresh(void)
{
}


void OLED_ShowString(uint8_t x, uint8_t y, const char *text)
{
    (void)x;

    if (y < 8U)
    {
        (void)snprintf(
            g_oled_lines[y],
            sizeof(g_oled_lines[y]),
            "%s",
            text);
    }
}


static void Receive301(uint32_t tick, uint8_t alive)
{
    CAN_Frame_t frame;

    BMS_PackVoltage(
        &frame,
        3850U,
        75U,
        CHG_STATE_IDLE,
        alive);

    g_test_tick = tick;
    Dash_UpdateData(&frame);
}


static void Receive302(uint32_t tick, uint8_t alive)
{
    CAN_Frame_t frame;

    BMS_PackTemp(&frame, 26U, alive);

    g_test_tick = tick;
    Dash_UpdateData(&frame);
}


static void Receive303(uint32_t tick, uint8_t alive, uint16_t fault)
{
    CAN_Frame_t frame;

    BMS_PackFault(&frame, fault, alive);

    g_test_tick = tick;
    Dash_UpdateData(&frame);
}

static void Receive304(uint32_t tick, uint8_t alive, int16_t current_ma)
{
    CAN_Frame_t frame;

    BMS_PackCurrent(&frame, current_ma, 0, 75U, alive);
    g_test_tick = tick;
    Dash_UpdateData(&frame);
}


int main(void)
{
    /* 上电等待窗口的边界。 */
    Dash_Init();

    Dash_UpdateCommStatus(499U);
    assert(g_dash_data.comm_301_timeout == 0U);
    assert(g_dash_data.comm_302_timeout == 0U);
    assert(g_dash_data.comm_303_timeout == 0U);
    assert(g_dash_data.comm_304_timeout == 0U);

    Dash_UpdateCommStatus(500U);
    assert(g_dash_data.comm_301_timeout == 1U);
    assert(g_dash_data.comm_302_timeout == 0U);
    assert(g_dash_data.comm_303_timeout == 1U);
    assert(g_dash_data.comm_304_timeout == 1U);

    Dash_UpdateCommStatus(1500U);
    assert(g_dash_data.comm_302_timeout == 1U);

    /* 收到四类有效报文后，各自的超时状态全部恢复。 */
    Receive301(2000U, 0U);
    Receive302(2000U, 0U);
    Receive303(2000U, 0U, 0U);
    Receive304(2000U, 0U, 120);

    assert(g_dash_data.comm_301_timeout == 0U);
    assert(g_dash_data.comm_302_timeout == 0U);
    assert(g_dash_data.comm_303_timeout == 0U);
    assert(g_dash_data.comm_304_timeout == 0U);

    /* 499ms时，100ms周期报文尚未达到500ms超时边界。 */
    Dash_UpdateCommStatus(2499U);
    assert(g_dash_data.comm_301_timeout == 0U);
    assert(g_dash_data.comm_303_timeout == 0U);
    assert(g_dash_data.comm_304_timeout == 0U);

    /* 500ms时，0x301和0x303超时，0x302仍在1500ms窗口内。 */
    Dash_UpdateCommStatus(2500U);
    assert(g_dash_data.comm_301_timeout == 1U);
    assert(g_dash_data.comm_302_timeout == 0U);
    assert(g_dash_data.comm_303_timeout == 1U);
    assert(g_dash_data.comm_304_timeout == 1U);

    Dash_UpdateCommStatus(3499U);
    assert(g_dash_data.comm_302_timeout == 0U);

    Dash_UpdateCommStatus(3500U);
    assert(g_dash_data.comm_302_timeout == 1U);

    /* 仅恢复0x303，不能顺便清0x301和0x302超时。 */
    Receive303(3600U, 1U, CAN_FAULT_OV);
    assert(g_dash_data.comm_301_timeout == 1U);
    assert(g_dash_data.comm_302_timeout == 1U);
    assert(g_dash_data.comm_303_timeout == 0U);

    /* 只有0x301丢失：其他有效数据继续显示。 */
    Dash_Init();
    Receive301(100U, 0U);
    Receive302(100U, 0U);
    Receive303(100U, 0U, CAN_FAULT_NTC_OPEN);
    Receive304(100U, 0U, 120);
    Receive302(700U, 1U);
    Receive303(700U, 1U, CAN_FAULT_NTC_OPEN);
    Receive304(700U, 1U, 121);

    g_test_tick = 700U;
    Dash_RefreshDisplay();

    assert(strcmp(g_oled_lines[1], "STATUS:CAN LOST") == 0);
    assert(strcmp(g_oled_lines[2], "Cell:CAN LOST") == 0);
    assert(strcmp(g_oled_lines[3], "Temp:26C") == 0);
    assert(strcmp(g_oled_lines[4], "SOC:75% SOH:--") == 0);
    assert(strcmp(g_oled_lines[5], "I:+121mA") == 0);
    assert(strcmp(g_oled_lines[6], "F:0008 NTCO") == 0);

    /* 只有0x302丢失：只将温度行标记为不可用。 */
    Dash_Init();
    Receive301(100U, 0U);
    Receive302(100U, 0U);
    Receive303(100U, 0U, 0U);
    Receive304(100U, 0U, -80);
    Receive301(1700U, 1U);
    Receive303(1700U, 1U, 0U);
    Receive304(1700U, 1U, -81);

    g_test_tick = 1700U;
    Dash_RefreshDisplay();

    assert(strcmp(g_oled_lines[1], "STANDBY") == 0);
    assert(strcmp(g_oled_lines[2], "Cell:3.850V") == 0);
    assert(strcmp(g_oled_lines[3], "Temp:CAN LOST") == 0);
    assert(strcmp(g_oled_lines[4], "SOC:75% SOH:75%") == 0);
    assert(strcmp(g_oled_lines[5], "I:-81mA") == 0);
    assert(strcmp(g_oled_lines[6], "Fault:NONE") == 0);

    /* 只有0x303丢失：保留最后可信掩码并标记CAN丢失。 */
    Dash_Init();
    Receive301(100U, 0U);
    Receive302(100U, 0U);
    Receive303(100U, 0U, CAN_FAULT_OV);
    Receive304(100U, 0U, 50);
    Receive301(700U, 1U);
    Receive302(700U, 1U);
    Receive304(700U, 1U, 51);

    g_test_tick = 700U;
    Dash_RefreshDisplay();

    assert(strcmp(g_oled_lines[6], "F:0001 CAN LOST") == 0);

    /* 所有BMS报文都停止超过1000ms，使用整屏总通信报警。 */
    Dash_Init();
    Receive301(100U, 0U);
    Receive302(100U, 0U);
    Receive303(100U, 0U, 0U);
    Receive304(100U, 0U, 10);

    g_test_tick = 1201U;
    Dash_RefreshDisplay();

    assert(strcmp(g_oled_lines[0], "BMS DASH") == 0);
    assert(strcmp(g_oled_lines[2], "CAN LOST!") == 0);

    puts("dashboard independent CAN timeout test passed");
    return 0;
}
