/*
 * 负载开关主机测试使用的最小STM32寄存器替身。
 * 这里只定义bsp_load_switch.c实际访问的GPIOB和RCC字段，测试不会访问硬件。
 */
#ifndef TEST_FAKE_STM32F10X_H
#define TEST_FAKE_STM32F10X_H

#include <stdint.h>

typedef struct
{
    /* 字段顺序保持STM32 GPIO寄存器布局，使被测代码可原样编译。 */
    volatile uint32_t CRL;
    volatile uint32_t CRH;
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t BRR;
} GPIO_TypeDef;

typedef struct
{
    /* 字段顺序覆盖RCC起始到APB2ENR，供测试观察GPIOB时钟使能位。 */
    volatile uint32_t CR;
    volatile uint32_t CFGR;
    volatile uint32_t CIR;
    volatile uint32_t APB2RSTR;
    volatile uint32_t APB1RSTR;
    volatile uint32_t AHBENR;
    volatile uint32_t APB2ENR;
} RCC_TypeDef;

extern GPIO_TypeDef g_test_gpio_b; /* 测试进程RAM中的伪GPIOB寄存器。 */
extern RCC_TypeDef g_test_rcc;     /* 测试进程RAM中的伪RCC寄存器。 */

/* 把生产代码中的外设名称重定向到RAM对象。 */
#define GPIOB (&g_test_gpio_b)
#define RCC   (&g_test_rcc)

#endif
