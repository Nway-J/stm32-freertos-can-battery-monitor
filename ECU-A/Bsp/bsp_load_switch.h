#ifndef __BSP_LOAD_SWITCH_H
#define __BSP_LOAD_SWITCH_H

/*
 * 文件名称：bsp_load_switch.h
 * 模块名称：TPS22919负载开关板级驱动
 *
 * 硬件连接：PB9 -> R5 -> TPS22919 ON。
 * ON为高电平有效；初始化和关闭状态均输出低电平。
 *
 * 模块职责：只把“负载接通/断开”转换为PB9电平，不判断何时应该
 * 接通负载。是否允许供电由BMS状态机决定。
 *
 * 当前硬件限制：TPS22919是单向负载开关，本模块实现的是板载负载
 * 通断演示，不等同于带背靠背MOS的完整充放电保护通路。
 */
/* 初始化PB9为推挽输出，并以关闭状态启动，防止上电误接通负载。 */
void LoadSwitch_Init(void);
/* PB9输出高电平，使TPS22919接通输入端到输出端。 */
void LoadSwitch_Enable(void);
/* PB9输出低电平，使TPS22919断开负载。 */
void LoadSwitch_Disable(void);

#endif /* __BSP_LOAD_SWITCH_H */
