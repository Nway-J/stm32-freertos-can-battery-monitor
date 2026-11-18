/*
 * 文件名称：app_flash_access.h
 * 模块名称：外部SPI Flash共享访问保护
 *
 * 模块职责：
 * 为故障日志任务、SOC存储路径和CLI的log/log clear命令提供同一把
 * FreeRTOS互斥锁，保证一个完整的Flash读、写、擦除或校验过程不会被
 * 另一个任务插入。
 *
 * 为什么使用Mutex：
 * Flash操作可能持续较长时间，不能用长临界区屏蔽中断；Mutex会让
 * 等待任务进入Blocked状态，同时保留FreeRTOS的优先级继承机制。
 *
 * 模块边界：
 * 本模块不执行任何SPI Flash命令，也不判断日志或SOC数据是否合法；
 * 它只管理“谁现在有权访问Flash”。
 */
#ifndef APP_FLASH_ACCESS_H
#define APP_FLASH_ACCESS_H

#include <stdint.h>

/* 在调度器启动前创建静态Mutex；重复调用不会重复创建。 */
void FlashAccess_Init(void);

/*
 * 获取Flash访问权。
 * 调度器尚未启动时返回1，因为此时不存在任务并发；调度器运行后会
 * 阻塞等待Mutex。初始化异常或调度器状态异常时返回0。
 */
uint8_t FlashAccess_Lock(void);

/* 释放当前任务持有的Flash访问权；必须与成功的Lock成对使用。 */
void FlashAccess_Unlock(void);

#endif
