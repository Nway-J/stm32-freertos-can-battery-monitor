/*
 * TPS22919板级驱动主机测试。
 * 通过伪STM32寄存器验证PB9模式和高低电平写入，不需要连接真实开发板。
 */
#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "stm32f10x.h"
#include "bsp_load_switch.h"

GPIO_TypeDef g_test_gpio_b; /* 伪GPIOB寄存器实例。 */
RCC_TypeDef g_test_rcc;     /* 伪RCC寄存器实例。 */

static void ResetFakeRegisters(void)
{
    /* 每个用例从复位态开始，避免上一用例留下寄存器位。 */
    (void)memset(&g_test_gpio_b, 0, sizeof(g_test_gpio_b));
    (void)memset(&g_test_rcc, 0, sizeof(g_test_rcc));
}

static void TestInitConfiguresPb9AndKeepsLoadOff(void)
{
    ResetFakeRegisters();
    /* 先把CRH全部置1，确保Init确实重写了PB9的4位配置。 */
    g_test_gpio_b.CRH = 0xFFFFFFFFUL;
    LoadSwitch_Init();

    /* 验证GPIOB时钟、PB9推挽输出模式以及默认关闭电平。 */
    assert((g_test_rcc.APB2ENR & (1UL << 3)) != 0UL);
    assert(((g_test_gpio_b.CRH >> 4) & 0xFUL) == 0x2UL);
    assert((g_test_gpio_b.BRR & (1UL << 9)) != 0UL);
}

static void TestEnableAndDisableDrivePb9(void)
{
    ResetFakeRegisters();
    LoadSwitch_Init();

    /* Enable应写BSRR置位PB9，Disable应写BRR清零PB9。 */
    LoadSwitch_Enable();
    assert((g_test_gpio_b.BSRR & (1UL << 9)) != 0UL);

    LoadSwitch_Disable();
    assert((g_test_gpio_b.BRR & (1UL << 9)) != 0UL);
}

int main(void)
{
    TestInitConfiguresPb9AndKeepsLoadOff();
    TestEnableAndDisableDrivePb9();
    return 0;
}
