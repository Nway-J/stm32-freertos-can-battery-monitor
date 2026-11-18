/*
 * 文件名称：app_flash_access.c
 *
 * 所有会访问外部SPI Flash的任务必须经过本文件取得同一把Mutex。
 * 锁保护的是一整个逻辑事务，例如“写入后回读校验”，而不只是某一次
 * SPI字节传输，否则别的任务可能在写入与校验之间改变Flash内容。
 */
#include "app_flash_access.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

/* 静态Mutex的控制块，由应用提供RAM，不从FreeRTOS Heap动态申请。 */
static StaticSemaphore_t g_flash_mutex_control;

/* Mutex句柄；0表示FlashAccess_Init尚未成功创建互斥锁。 */
static SemaphoreHandle_t g_flash_mutex_handle = 0;

void FlashAccess_Init(void)
{
    /* 防止重复初始化覆盖已有句柄或破坏正在使用的Mutex状态。 */
    if (g_flash_mutex_handle == 0)
    {
        /* 使用静态创建接口，内存占用固定，便于嵌入式系统评估Heap。 */
        g_flash_mutex_handle =
            xSemaphoreCreateMutexStatic(&g_flash_mutex_control);
    }
}

uint8_t FlashAccess_Lock(void)
{
    /* 查询调度器状态，以兼容启动阶段扫描Flash的调用路径。 */
    BaseType_t scheduler_state = xTaskGetSchedulerState();

    /*
     * 调度器启动前只有main上下文，不会与其他任务并发，因此无需Take。
     * 这也允许上电阶段在任务创建前完成日志/SOC扫描。
     */
    if (scheduler_state == taskSCHEDULER_NOT_STARTED)
    {
        return 1U;
    }

    if ((scheduler_state != taskSCHEDULER_RUNNING) ||
        (g_flash_mutex_handle == 0))
    {
        return 0U;
    }

    /*
     * 无限等待由调用任务进入Blocked状态实现，不会忙等占用CPU。
     * Mutex还提供优先级继承，降低低优先级持锁者造成优先级反转的风险。
     */
    return (xSemaphoreTake(g_flash_mutex_handle, portMAX_DELAY) == pdTRUE) ?
           1U : 0U;
}

void FlashAccess_Unlock(void)
{
    /* 调度器启动前Lock没有真正取得Mutex，所以这里也不执行Give。 */
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED)
    {
        return;
    }

    if (g_flash_mutex_handle != 0)
    {
        (void)xSemaphoreGive(g_flash_mutex_handle);
    }
}

    /* 调度器被挂起或Mutex未创建时不能安全地阻塞等待。 */
    /* 句柄有效时归还Mutex，唤醒等待Flash的最高优先级任务。 */
