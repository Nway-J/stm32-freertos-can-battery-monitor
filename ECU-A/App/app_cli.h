/*
 * 文件名称：app_cli.h
 *
 * 模块名称：USART命令行诊断接口
 *
 * 模块职责：
 * 1. 从USART RX环形缓冲区非阻塞读取字节并组装完整命令；
 * 2. 查询Sensor、BMS、FaultManager、CAN和Flash日志状态；
 * 3. 执行故障注入、日志清除、看门狗测试和软件复位等诊断操作；
 * 4. 向串口输出便于人工阅读和定位问题的诊断结果。
 *
 * 当前FreeRTOS归属：
 * CLI_Init()和CLI_Process()由DiagnosticTask调用。USART中断只把收到的
 * 字节写入BSP环形缓冲区，不在中断中解析命令或执行耗时操作。
 *
 * 与故障管理器的边界：
 * CLI故障注入只设置测试条件，不修改ADC数据，也不直接修改活动故障码；
 * 后续确认、锁存、恢复、CAN通知和日志记录仍由正常业务路径完成。
 */
#ifndef APP_CLI_H
#define APP_CLI_H

#include <stdint.h>

/* 成功提交给命令分发器的命令总数，已知和未知命令都计入。 */
extern volatile uint32_t g_cli_command_count;

/* 无法识别的命令或不支持的故障注入名称累计次数。 */
extern volatile uint32_t g_cli_unknown_count;

/* 清空行缓冲和诊断计数，并输出CLI就绪信息与首次提示符。 */
void CLI_Init(void);

/* 非阻塞处理RX环形缓冲区中的有限数量字节，由DiagnosticTask周期调用。 */
void CLI_Process(void);

#endif
