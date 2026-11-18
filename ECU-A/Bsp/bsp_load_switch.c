/*
 * 文件名称：bsp_load_switch.c
 *
 * 该文件只操作固定硬件连接PB9。项目硬件已经确定，因此不再为了一个
 * 不会更换的引脚增加宏和运行状态缓存，保持板级驱动简单直接。
 */
#include "bsp_load_switch.h"
#include "stm32f10x.h"

void LoadSwitch_Init(void)
{
    /* PB9属于GPIOB，先打开端口时钟。 */
    RCC->APB2ENR |= (1U << 3);

    /*
     * 在改变GPIO模式前先把输出锁存器置低。
     * 这样PB9从复位输入态切换为输出态时不会短暂打开负载。
     */
    GPIOB->BRR = (1U << 9);

    /* PB9配置为2MHz通用推挽输出：MODE=10，CNF=00。 */
    GPIOB->CRH &= ~(0xFU << 4);
    GPIOB->CRH |=  (0x2U << 4);
}

void LoadSwitch_Enable(void)
{
    /* TPS22919的ON脚高电平有效。 */
    GPIOB->BSRR = (1U << 9);
}

void LoadSwitch_Disable(void)
{
    /* BRR写1只清除对应输出位，不影响GPIOB的其他引脚。 */
    GPIOB->BRR = (1U << 9);
}
