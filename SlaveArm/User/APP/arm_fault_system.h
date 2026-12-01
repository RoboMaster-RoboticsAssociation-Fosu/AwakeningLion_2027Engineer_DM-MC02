#ifndef ARM_FAULT_SYSTEM_H
#define ARM_FAULT_SYSTEM_H

#include <stdbool.h>
#include "fault_code.h"

/** @brief One H7 fault. A zero request ID denotes a fault independent of motion. */
typedef struct
{
    uint32_t session;
    uint32_t request_id;
    uint32_t event_id;
    FaultCode_t code;
} ArmFaultEvent_t;

/** @brief Publish from task context; control decisions remain at the producer. */
void ArmFaultSystem_Report(uint32_t session, uint32_t request_id, FaultCode_t code);
bool ArmFaultSystem_Take(ArmFaultEvent_t *event);

#endif
