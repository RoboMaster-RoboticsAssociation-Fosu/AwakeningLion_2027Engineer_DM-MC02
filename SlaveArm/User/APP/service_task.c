/**
 * @file service_task.c
 * @brief 低优先级周期线程，维护 LED 和 UART 调试。
 */
#include "service_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "led_system.h"
#include "stm32h7xx_hal.h"
#include "debug_link_system.h"

#define SERVICE_TASK_PERIOD_MS 10U
void ServiceTask_Run(void)
{
    const TickType_t period = pdMS_TO_TICKS(SERVICE_TASK_PERIOD_MS);
    TickType_t previous = xTaskGetTickCount();
    for (;;) {
        LedSystem_Step(HAL_GetTick());
        DebugLinkSystem_Step();
        (void)xTaskDelayUntil(&previous, period);
    }
}
