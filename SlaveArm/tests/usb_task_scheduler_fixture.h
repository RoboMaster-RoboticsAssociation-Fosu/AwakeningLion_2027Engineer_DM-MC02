/* Windows 主机回归的 RTOS 边界。实际 CDC 回调和 USB 任务函数均从生产代码编译。
 * 用记录通知和阻塞时间代替 Cortex-M 上下文切换，供两个主机测试共用。 */
#ifndef USB_TASK_SCHEDULER_FIXTURE_H
#define USB_TASK_SCHEDULER_FIXTURE_H

#include <assert.h>
#include <setjmp.h>
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

static unsigned int usb_test_notifications;
static TickType_t usb_test_wait_ticks;
static jmp_buf usb_test_blocked;
osThreadId_t usbTaskHandle = &usb_test_notifications;

void vTaskGenericNotifyGiveFromISR(TaskHandle_t task, UBaseType_t index, BaseType_t *woken)
{
    assert((osThreadId_t)task == usbTaskHandle && index == 0U);
    ++usb_test_notifications;
    *woken = pdTRUE;
}

uint32_t ulTaskGenericNotifyTake(UBaseType_t index, BaseType_t clear, TickType_t ticks)
{
    assert(index == 0U && clear == pdTRUE);
    usb_test_wait_ticks = ticks;
    longjmp(usb_test_blocked, 1);
}

/* The ARM port writes PendSV here. Observe the requested yield on the host. */
#undef portYIELD_FROM_ISR
#define portYIELD_FROM_ISR(woken) assert((woken) == pdTRUE)

#endif
