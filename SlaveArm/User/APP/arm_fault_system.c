#include "arm_fault_system.h"
#include "FreeRTOS.h"
#include "task.h"

#define ARM_FAULT_QUEUE_CAPACITY 16U
#define ARM_FAULT_UNSOLICITED_LIMIT 12U

/** @brief Fixed-size queue shared by ArmTask and ServiceTask; newest evidence survives overflow. */
static struct
{
    ArmFaultEvent_t events[ARM_FAULT_QUEUE_CAPACITY];
    uint32_t next_id;
    uint8_t read;
    uint8_t count;
} g_arm_faults;

void ArmFaultSystem_Report(uint32_t session, uint32_t request_id, FaultCode_t code)
{
    uint8_t write;
    if (code == FAULT_NONE) { return; }
    taskENTER_CRITICAL();
    /* Preserve room for the causal rejection while diagnostics arrive from other tasks. */
    if (request_id == 0U && g_arm_faults.count >= ARM_FAULT_UNSOLICITED_LIMIT)
    {
        taskEXIT_CRITICAL();
        return;
    }
    if (g_arm_faults.count == ARM_FAULT_QUEUE_CAPACITY)
    {
        g_arm_faults.read = (uint8_t)((g_arm_faults.read + 1U) % ARM_FAULT_QUEUE_CAPACITY);
        --g_arm_faults.count;
    }
    write = (uint8_t)((g_arm_faults.read + g_arm_faults.count) % ARM_FAULT_QUEUE_CAPACITY);
    if (++g_arm_faults.next_id == 0U) { ++g_arm_faults.next_id; }
    g_arm_faults.events[write] = (ArmFaultEvent_t){session, request_id, g_arm_faults.next_id, code};
    ++g_arm_faults.count;
    taskEXIT_CRITICAL();
}

bool ArmFaultSystem_Take(ArmFaultEvent_t *event)
{
    bool available;
    taskENTER_CRITICAL();
    available = g_arm_faults.count != 0U;
    if (available)
    {
        *event = g_arm_faults.events[g_arm_faults.read];
        g_arm_faults.read = (uint8_t)((g_arm_faults.read + 1U) % ARM_FAULT_QUEUE_CAPACITY);
        --g_arm_faults.count;
    }
    taskEXIT_CRITICAL();
    return available;
}
