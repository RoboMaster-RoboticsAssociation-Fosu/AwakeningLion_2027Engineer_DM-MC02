/**
 * @file service_task.c
 * @brief 同一后台任务处理周期服务和USB事件；发送完成可提前唤醒，不改变采样周期。
 */
#include "service_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "led_system.h"
#include "stm32h7xx_hal.h"
#include "debug_link_system.h"
#include "arm_usb_system.h"

#define SERVICE_TASK_PERIOD_MS 10U
static TaskHandle_t g_service_task;

void ServiceTask_WakeFromISR(void)
{
    BaseType_t higher_priority_woken = pdFALSE;
    if (g_service_task != NULL)
    {
        vTaskNotifyGiveFromISR(g_service_task, &higher_priority_woken);
        portYIELD_FROM_ISR(higher_priority_woken);
    }
}

void ServiceTask_Run(void)
{
    const TickType_t period = pdMS_TO_TICKS(SERVICE_TASK_PERIOD_MS);
    TickType_t previous = xTaskGetTickCount() - period;
    g_service_task = xTaskGetCurrentTaskHandle();
    for (;;)
    {
        TickType_t now = xTaskGetTickCount();
        if ((TickType_t)(now - previous) >= period)
        {
            previous = now;
            LedSystem_Step(HAL_GetTick());
            DebugLinkSystem_Step();
        }
        ArmUsbSystem_Step();
        now = xTaskGetTickCount();
        /* 通知只推进IO；LED/DebugLink及反馈采样仍有各自的10ms到期条件。 */
        (void)ulTaskNotifyTake(pdTRUE, (TickType_t)(now - previous) >= period
            ? 0U : period - (TickType_t)(now - previous));
    }
}
