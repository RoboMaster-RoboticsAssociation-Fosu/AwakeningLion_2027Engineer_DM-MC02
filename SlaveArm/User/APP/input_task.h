/** @file input_task.h @brief 本板输入及板间快照转发 owner。 */
#ifndef INPUT_TASK_H
#define INPUT_TASK_H

#include "Remote_Control.h"
#include <stdbool.h>
#include "arm_task.h"
#include "rc_system.h"

/* 输入来源只在此处选择；观测内容仍由 DEBUG_LINK_ACTIVE_VIEW 独立选择。 */
#define ARM_INPUT_SOURCE_APPLICATION 0
#define ARM_INPUT_SOURCE_DEBUG_LINK  1
#ifndef ARM_INPUT_SOURCE
#define ARM_INPUT_SOURCE ARM_INPUT_SOURCE_APPLICATION
#endif
#if (ARM_INPUT_SOURCE != ARM_INPUT_SOURCE_APPLICATION) && \
    (ARM_INPUT_SOURCE != ARM_INPUT_SOURCE_DEBUG_LINK)
#error "Unsupported ARM_INPUT_SOURCE"
#endif

/** @brief 上电锁定；从臂直接接收 DBUS。 */
typedef struct
{
    uint32_t tcp_epoch; /* One selection token per physical admission. */
    bool locked;
    bool handover_hold; /* 已使能的臂在换源后维持承重，等待真实的拨杆操作。 */
    RC_EdgeCursor_t remote_edge_cursor;
    uint32_t source_generation;
    RcSystemSourceStatus_t remote_source;
    ArmTaskCommand_t arm_command;
    bool hand_guiding; /* 手扶模式跨遥控帧保持，直到失能、掉线或其他控制请求。 */
    ArmLocalPose_e local_pose;
    bool gripper_stick_ready; /* 失能或断线后需要 CH1 回中一次。 */
} InputTask_t;

#ifdef __cplusplus
extern "C" {
#endif
/** @brief 1 ms 输入生命周期，包含板间接收解析和 5 ms 快照发送。 */
void InputTask_Run(void);
#ifdef __cplusplus
}
#endif
#endif /* INPUT_TASK_H */
