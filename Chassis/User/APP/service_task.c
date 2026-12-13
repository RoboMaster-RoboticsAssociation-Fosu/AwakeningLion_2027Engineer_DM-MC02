/**
 ******************************************************************************
 * @file    service_task.c
 * @brief   后台服务 RTOS owner 任务。
 ******************************************************************************
 */

#include "service_task.h"

#include "FreeRTOS.h"
#include "task.h"
#include "led_system.h"
#include "stm32h7xx_hal.h"
#include "vofa_system.h"

#define SERVICE_TASK_PERIOD_MS 10U

void ServiceTask_Run(void)
{
    const TickType_t period_ticks = pdMS_TO_TICKS(SERVICE_TASK_PERIOD_MS);
    TickType_t wake_time = xTaskGetTickCount();

    configASSERT(period_ticks > 0U);

    for (;;)
    {
        const uint32_t now_ms = HAL_GetTick();
        LedSystem_Step(now_ms);
        VofaSystem_Step();

        if (xTaskDelayUntil(&wake_time, period_ticks) == pdFALSE)
        {
            /* 超期后阻塞让出 CPU 并重建基准，避免连续追赶补发。 */
            vTaskDelay(1U);
            wake_time = xTaskGetTickCount();
        }
    }
}
