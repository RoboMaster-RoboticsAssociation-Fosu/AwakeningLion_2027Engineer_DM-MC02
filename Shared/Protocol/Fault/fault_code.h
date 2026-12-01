#ifndef FAULT_CODE_H
#define FAULT_CODE_H

#include <stdint.h>

/** @brief Stable protocol fields. Published numbers are append-only. */
typedef uint32_t FaultCode_t;
#define FAULT_NONE UINT32_C(0)

enum
{
    FAULT_MODULE_TRAJECTORY = 1, FAULT_MODULE_ARM = 2, FAULT_MODULE_GRIPPER = 3,
    FAULT_MODULE_MOTOR = 4, FAULT_MODULE_CAN = 5, FAULT_MODULE_REMOTE = 6,
    FAULT_MODULE_USB = 7, FAULT_MODULE_BOARD_LINK = 8, FAULT_MODULE_DEBUG_LINK = 9
};
enum
{
    FAULT_PHASE_RECEIVE = 0, FAULT_PHASE_START = 1, FAULT_PHASE_RUN = 2,
    FAULT_PHASE_STOP = 3, FAULT_PHASE_SEND = 4
};
enum
{
    FAULT_OBJECT_ROLL3 = 6, FAULT_OBJECT_GRIP = 7, FAULT_OBJECT_COUPLED_PAIR = 8,
    FAULT_OBJECT_CAN1 = 9, FAULT_OBJECT_CAN2 = 10, FAULT_OBJECT_ALL = 255
};
enum
{
    FAULT_CHECK_POSITION = 1, FAULT_CHECK_VELOCITY = 2, FAULT_CHECK_TRACKING = 3,
    FAULT_CHECK_FEEDBACK = 4, FAULT_CHECK_LEASE = 5, FAULT_CHECK_CALIBRATION = 6,
    FAULT_CHECK_ACCELERATION = 7, FAULT_CHECK_PERIOD = 8, FAULT_CHECK_MASK = 9,
    FAULT_CHECK_PERMISSION = 10, FAULT_CHECK_PARAMETERS = 11, FAULT_CHECK_TRAVEL = 12,
    FAULT_CHECK_DEADLINE = 13, FAULT_CHECK_ENABLE = 14, FAULT_CHECK_QUEUE = 15,
    FAULT_CHECK_FRAME = 16, FAULT_CHECK_CHECKSUM = 17, FAULT_CHECK_TORQUE = 18,
    FAULT_CHECK_SESSION = 19, FAULT_CHECK_SEQUENCE = 20, FAULT_CHECK_DRIVE_STATE = 21,
    FAULT_CHECK_CONTROL = 22, FAULT_CHECK_FOLLOW_STEP = 23, FAULT_CHECK_BUS = 24
};
enum
{
    FAULT_CONDITION_ABOVE = 1, FAULT_CONDITION_BELOW = 2, FAULT_CONDITION_INVALID = 3,
    FAULT_CONDITION_MISSING = 4, FAULT_CONDITION_TIMEOUT = 5, FAULT_CONDITION_DENIED = 6,
    FAULT_CONDITION_FAILED = 7, FAULT_CONDITION_FULL = 8, FAULT_CONDITION_NOT_READY = 9,
    FAULT_CONDITION_MISMATCH = 10, FAULT_CONDITION_BUS_OFF = 11
};

/** @brief Pack a single check outcome; phase and condition occupy four bits each. */
static inline FaultCode_t FaultCode_Make(uint8_t module, uint8_t phase, uint8_t object,
                                         uint8_t check, uint8_t condition)
{
    return ((uint32_t)module << 24U) | (((uint32_t)phase & 15U) << 20U) |
           ((uint32_t)object << 12U) | ((uint32_t)check << 4U) | ((uint32_t)condition & 15U);
}

static inline uint8_t FaultCode_Module(FaultCode_t code) { return (uint8_t)(code >> 24U); }
static inline uint8_t FaultCode_Phase(FaultCode_t code) { return (uint8_t)((code >> 20U) & 15U); }
static inline uint8_t FaultCode_Object(FaultCode_t code) { return (uint8_t)(code >> 12U); }
static inline uint8_t FaultCode_Check(FaultCode_t code) { return (uint8_t)(code >> 4U); }
static inline uint8_t FaultCode_Condition(FaultCode_t code) { return (uint8_t)(code & 15U); }

#endif
