/*
 * 主机侧测试：验证OLED整屏数据使用一次连续I2C事务发送。
 * 命令仍可使用短WriteBuffer事务；1024字节显存不能逐字节重复START/STOP。
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "bsp_oled.h"

static uint32_t g_write_buffer_calls;
static uint32_t g_start_calls;
static uint32_t g_stop_calls;
static uint32_t g_send_addr_calls;
static uint32_t g_send_data_calls;
static uint32_t g_wait_ack_calls;

void I2C1_WriteBuffer(uint8_t dev_addr, uint8_t *buffer, uint16_t len)
{
    (void)dev_addr;
    (void)buffer;
    (void)len;
    g_write_buffer_calls++;
}

void I2C1_Start(void) { g_start_calls++; }
void I2C1_Stop(void) { g_stop_calls++; }

void I2C1_SendAddr(uint8_t addr_7bit, uint8_t rw)
{
    (void)addr_7bit;
    (void)rw;
    g_send_addr_calls++;
}

void I2C1_SendData(uint8_t data)
{
    (void)data;
    g_send_data_calls++;
}

uint8_t I2C1_WaitAck(void)
{
    g_wait_ack_calls++;
    return 0U;
}

int main(void)
{
    OLED_Refresh();

    /* 设置列和页范围共6个命令，各使用一次短事务。 */
    assert(g_write_buffer_calls == 6U);

    /* 控制字节0x40和1024字节显存共用一次连续数据事务。 */
    assert(g_start_calls == 1U);
    assert(g_send_addr_calls == 1U);
    assert(g_send_data_calls == 1025U);
    assert(g_wait_ack_calls == 1025U);
    assert(g_stop_calls == 1U);

    puts("OLED continuous refresh transport test passed");
    return 0;
}
