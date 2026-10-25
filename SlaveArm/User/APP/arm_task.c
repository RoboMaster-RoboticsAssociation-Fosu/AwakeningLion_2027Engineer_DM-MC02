/**
 * @file arm_task.c
 * @brief 新机械臂固定装配及电机内部 MIT 角度闭环。
 * @note 调试阶段由 DebugLink/Keil 改目标/增益；新自定义控制器协议尚未接入。
 *       范围：全部 8 轴；移除条件：新控制器目标输入经过确认并正式接入。
 */
#include "arm_task.h"

#include "FreeRTOS.h"
#include "task.h"
#include "bsp_dwt.h"
#include "fdcan.h"
#include "led_system.h"
#include <math.h>

#define ARM_TASK_PERIOD_MS 1U
#define ARM_FEEDBACK_TIMEOUT_MS 50U
#define ARM_MANAGEMENT_PERIOD_MS 10U

ArmTask_t g_arm_task = {
    .damiao_motor = {
        [ARM_JOINT_YAW] = DM_MOTOR_CREATE(Mit_mode, DM_J4340, 0x01U, 0x11U),
        [ARM_JOINT_PITCH1] = DM_MOTOR_CREATE(Mit_mode, DM_J10010L, 0x02U, 0x12U),
        [ARM_JOINT_ROLL1] = DM_MOTOR_CREATE(Mit_mode, DM_J4340, 0x03U, 0x13U),
        [ARM_JOINT_PITCH2] = DM_MOTOR_CREATE(Mit_mode, DM_J4340, 0x04U, 0x14U),
        [ARM_JOINT_ROLL2] = DM_MOTOR_CREATE(Mit_mode, DM_J4310, 0x05U, 0x15U),
        [ARM_JOINT_PITCH3] = DM_MOTOR_CREATE(Mit_mode, DM_J4310, 0x06U, 0x16U),
    },
    .rs05_motor = {
        [0] = RS05_MOTOR_CREATE(RS05_MOTOR_PROTOCOL_MIT, 0x07U, 0xFDU),
        [1] = RS05_MOTOR_CREATE(RS05_MOTOR_PROTOCOL_MIT, 0x08U, 0xFDU),
    },
    .control = {
        /* 电机内部 MIT PD 初值；注释为协议范围，MIT 无 Ki 参数。 */
        .mit_gain = {
            [ARM_JOINT_YAW] = { /* J4340 */
                .kp = 0.0f, /* 0~500 N.m/rad */
                .kd = 0.0f, /* 0~5 N.m.s/rad */
            },
            [ARM_JOINT_PITCH1] = { /* J10010L */
                .kp = 0.0f, /* 0~500 N.m/rad */
                .kd = 0.0f, /* 0~5 N.m.s/rad */
            },
            [ARM_JOINT_ROLL1] = { /* J4340 */
                .kp = 0.0f, /* 0~500 N.m/rad */
                .kd = 0.0f, /* 0~5 N.m.s/rad */
            },
            [ARM_JOINT_PITCH2] = { /* J4340 */
                .kp = 0.0f, /* 0~500 N.m/rad */
                .kd = 0.0f, /* 0~5 N.m.s/rad */
            },
            [ARM_JOINT_ROLL2] = { /* J4310 */
                .kp = 0.0f, /* 0~500 N.m/rad */
                .kd = 0.0f, /* 0~5 N.m.s/rad */
            },
            [ARM_JOINT_PITCH3] = { /* J4310 */
                .kp = 24.0f, /* 0~500 N.m/rad */
                .kd = 1.0f, /* 0~5 N.m.s/rad */
            },
            [ARM_JOINT_ROLL3] = { /* RS05 */
                .kp = 48.0f, /* 0~500 N.m/rad */
                .kd = 1.0f, /* 0~5 N.m.s/rad */
            },
            [ARM_JOINT_GRIP] = { /* RS05 */
                .kp = 48.0f, /* 0~500 N.m/rad */
                .kd = 1.0f, /* 0~5 N.m.s/rad */
            },
        },
    },
};

/* 两个厂商各自保留驱动实例，不建立通用电机注册表或转发适配函数。 */
static FDCAN_HandleTypeDef *const g_arm_dm_bus[ARM_DAMIAO_MOTOR_COUNT] = {
    &hfdcan1, &hfdcan1, &hfdcan1, &hfdcan2, &hfdcan2, &hfdcan2,
};
static ArmTaskCommand_t g_arm_input;
static uint32_t g_arm_management_time_ms;
static bool g_arm_management_started;
static bool g_arm_previous_enabled;

/** @brief 调试期每轴独立确认使能，不以其他轴的状态作为运行条件。 */
typedef enum
{
    ARM_CONTROL_DISABLED = 0,
    ARM_CONTROL_ENABLING,
    ARM_CONTROL_ACTIVE
} ArmControlState_e;

/** @brief 仅供 owner 使用的逐轴使能证据和首帧标志，不向调试接口暴露调度状态。 */
static struct
{
    ArmControlState_e state;
    uint32_t enable_sequence;
    uint32_t enable_time_ms;
    bool motion_started;
} g_arm_joint[ARM_JOINT_COUNT];

/** @brief ServiceTask 只写待应用值；ArmTask 独占控制字段和发送后的回写。 */
static struct
{
    float values[ARM_JOINT_COUNT][ARM_DEBUG_PARAMETER_COUNT];
    uint8_t pending[ARM_JOINT_COUNT];
} g_arm_debug;

bool ArmTask_SetDebugValue(ArmJoint_e joint, ArmDebugParameter_e parameter, float value)
{
    if (((uint32_t)joint >= (uint32_t)ARM_JOINT_COUNT) ||
        ((uint32_t)parameter >= (uint32_t)ARM_DEBUG_PARAMETER_COUNT) || !isfinite(value))
    {
        return false;
    }
    taskENTER_CRITICAL();
    if ((parameter == ARM_DEBUG_TARGET_RAD) && g_arm_input.freeze_targets)
    {
        /* 拒绝冻结期间的新目标，避免跨任务排队后在 RC 恢复首周期执行。 */
        taskEXIT_CRITICAL();
        return false;
    }
    g_arm_debug.values[joint][parameter] = value;
    g_arm_debug.pending[joint] |= (uint8_t)(1U << (uint32_t)parameter);
    taskEXIT_CRITICAL();
    return true;
}

/** @brief owner 消费本周期调参；冻结期间清除目标请求，恢复后不回放旧目标。 */
static void arm_task_apply_debug_configuration(bool freeze_targets)
{
    uint32_t joint;

    taskENTER_CRITICAL();
    for (joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        uint8_t pending = g_arm_debug.pending[joint];
        if (!freeze_targets && ((pending & (1U << ARM_DEBUG_TARGET_RAD)) != 0U))
        {
            g_arm_task.control.joint_target_rad[joint] =
                g_arm_debug.values[joint][ARM_DEBUG_TARGET_RAD];
        }
        if ((pending & (1U << ARM_DEBUG_KP)) != 0U)
        {
            g_arm_task.control.mit_gain[joint].kp = g_arm_debug.values[joint][ARM_DEBUG_KP];
        }
        if ((pending & (1U << ARM_DEBUG_KD)) != 0U)
        {
            g_arm_task.control.mit_gain[joint].kd = g_arm_debug.values[joint][ARM_DEBUG_KD];
        }
        g_arm_debug.pending[joint] = 0U;
    }
    taskEXIT_CRITICAL();
}

void ArmTask_Notify(const ArmTaskCommand_t *command)
{
    if (command == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    g_arm_input = *command;
    taskEXIT_CRITICAL();
}

void ArmTask_OnCanRx(FDCAN_HandleTypeDef *hcan,
                      const FDCAN_RxHeaderTypeDef *header,
                      const uint8_t *data, uint32_t data_length)
{
    uint32_t index;
    uint32_t first;

    if ((hcan == NULL) || (header == NULL) || (data == NULL) ||
        (data_length != 8U) || (header->DataLength != FDCAN_DLC_BYTES_8) ||
        (header->IdType != FDCAN_STANDARD_ID) ||
        (header->RxFrameType != FDCAN_DATA_FRAME) ||
        (header->FDFormat != FDCAN_CLASSIC_CAN) ||
        (header->BitRateSwitch != FDCAN_BRS_OFF))
    {
        return;
    }
    if (hcan == &hfdcan3)
    {
        for (index = 0U; index < ARM_RS05_MOTOR_COUNT; index++)
        {
            (void)RS05_Motor_OnRx(&g_arm_task.rs05_motor[index], header, data,
                                  data_length, DWT_GetTimeMs());
        }
        return;
    }
    if ((hcan != &hfdcan1) && (hcan != &hfdcan2))
    {
        return;
    }
    first = hcan == &hfdcan1 ? 0U : 3U;
    for (index = first; index < first + 3U; index++)
    {
        DM_Motor_Info_t *motor = &g_arm_task.damiao_motor[index];
        if (header->Identifier != motor->ID_Set.RxIdentifier)
        {
            continue;
        }
        if ((data[0] & 0x0FU) == motor->ID_Set.TxIdentifier)
        {
            DM_Motor_Info_Update(motor, data, header->DataLength);
        }
        return;
    }
}

/** @brief 在同一临界区提取本周期运动反馈，不持锁发送 CAN。 */
static uint32_t arm_task_snapshot_feedback(void)
{
    uint32_t index;
    uint32_t now_ms;

    taskENTER_CRITICAL();
    /* 同步取时，避免 tick 边界上的新反馈时间晚于 owner 先前取到的 now。 */
    now_ms = DWT_GetTimeMs();
    for (index = 0U; index < ARM_DAMIAO_MOTOR_COUNT; index++)
    {
        DM_Motor_Info_t *motor = &g_arm_task.damiao_motor[index];
        ArmJointFeedback_t *feedback = &g_arm_task.joint_feedback[index];
        if (motor->feedback_valid &&
            ((uint32_t)(now_ms - motor->last_feedback_time_ms) > ARM_FEEDBACK_TIMEOUT_MS))
        {
            motor->feedback_valid = false;
        }
        feedback->angle_rad = motor->Data.pos;
        feedback->velocity_rad_s = motor->Data.vel;
        feedback->torque_nm = motor->Data.tor;
        feedback->received_time_ms = motor->last_feedback_time_ms;
        feedback->sequence = motor->feedback_sequence;
        feedback->state = (uint8_t)motor->Data.state;
        feedback->valid = motor->feedback_valid;
        feedback->fault = motor->feedback_valid &&
            (motor->Data.state != DM_MOTOR_STATE_DISABLED) &&
            (motor->Data.state != DM_MOTOR_STATE_ENABLED);
    }
    for (index = 0U; index < ARM_RS05_MOTOR_COUNT; index++)
    {
        RS05_Motor_Info_t *motor = &g_arm_task.rs05_motor[index];
        ArmJointFeedback_t *feedback =
            &g_arm_task.joint_feedback[ARM_JOINT_ROLL3 + index];
        if (motor->feedback.valid &&
            ((uint32_t)(now_ms - motor->feedback.last_update_ms) > ARM_FEEDBACK_TIMEOUT_MS))
        {
            motor->feedback.valid = false;
        }
        feedback->angle_rad = motor->feedback.data.position_rad;
        feedback->velocity_rad_s = motor->feedback.data.velocity_rad_s;
        feedback->torque_nm = motor->feedback.data.torque_nm;
        feedback->received_time_ms = motor->feedback.last_update_ms;
        feedback->sequence = motor->feedback.sequence;
        feedback->state = motor->feedback.data.state;
        feedback->valid = motor->feedback.valid;
        feedback->fault = motor->feedback.valid && motor->feedback.data.fault;
    }
    taskEXIT_CRITICAL();
    return now_ms;
}

/* BEGIN 电机未装齐阶段的独立调试策略。
 * 原因：各轴分开采购/调试，缺失或异常轴不能阻断已连接轴。
 * 范围：反馈诊断、逐轴使能确认和 MIT 发送；仅遥控失能统一发送失能命令。
 * 移除条件：整机装配完成，并确认恢复整臂联动保护的正式控制策略。
 */

/** @brief 更新单轴链路状态并返回诊断结果，不改动其他轴或发出停机命令。 */
static ArmTaskError_e arm_task_feedback_status(uint32_t joint, uint32_t now_ms)
{
    const ArmJointFeedback_t *feedback = &g_arm_task.joint_feedback[joint];
    uint8_t running_state = joint < ARM_DAMIAO_MOTOR_COUNT ? 1U : 2U;

    if (!feedback->valid ||
        ((uint32_t)(now_ms - feedback->received_time_ms) > ARM_FEEDBACK_TIMEOUT_MS))
    {
        g_arm_task.motor_link_state[joint] = feedback->sequence == 0U
            ? ARM_MOTOR_LINK_UNKNOWN : ARM_MOTOR_LINK_OFFLINE;
        return ARM_TASK_ERROR_MOTOR_LOST;
    }
    if (feedback->fault || !isfinite(feedback->angle_rad) ||
        !isfinite(feedback->velocity_rad_s) || !isfinite(feedback->torque_nm))
    {
        g_arm_task.motor_link_state[joint] = ARM_MOTOR_LINK_ERROR;
        return ARM_TASK_ERROR_MOTOR_FAULT;
    }
    g_arm_task.motor_link_state[joint] = feedback->state == running_state
        ? ARM_MOTOR_LINK_ENABLED
        : (feedback->state == 0U ? ARM_MOTOR_LINK_DISABLED : ARM_MOTOR_LINK_ONLINE);
    return ARM_TASK_ERROR_NONE;
}

/** @brief 固定厂商/总线映射下的单轴使能或失能；失败只返回本轴错误。 */
static ArmTaskError_e arm_task_send_management(uint32_t joint, bool enabled)
{
    if (joint < ARM_DAMIAO_MOTOR_COUNT)
    {
        uint16_t identifier = (uint16_t)g_arm_task.damiao_motor[joint].ID_Set.TxIdentifier;
        uint8_t status = enabled
            ? DM_Enable_Motor(g_arm_dm_bus[joint], identifier, Mit_mode, 0U)
            : DM_Disable_Motor(g_arm_dm_bus[joint], identifier, Mit_mode, 0U);
        return status == 0U ? ARM_TASK_ERROR_NONE : ARM_TASK_ERROR_SEND_FAILED;
    }
    else
    {
        RS05_Motor_Info_t *motor = &g_arm_task.rs05_motor[joint - ARM_JOINT_ROLL3];
        RS05_Motor_Status_e status = enabled
            ? RS05_Motor_Enable(&hfdcan3, motor) : RS05_Motor_Disable(&hfdcan3, motor);
        return status == RS05_MOTOR_OK ? ARM_TASK_ERROR_NONE : ARM_TASK_ERROR_SEND_FAILED;
    }
}

/**
 * @brief 单轴有限值校验 → 驱动限幅/发送 → 成功回写；失败不覆盖已下发记录。
 * @note 速度和前馈力矩均为 0，Kp/Kd 由电机内部使用，H7 不计算 PD。
 */
static ArmTaskError_e arm_task_send_motion(uint32_t joint, bool freeze_targets)
{
    /* 首帧尚未成功时使用本次使能对齐的反馈角，不能冻结到上次会话的旧目标。 */
    float target = (freeze_targets && g_arm_joint[joint].motion_started)
        ? g_arm_task.control.applied_target_rad[joint] : g_arm_task.control.joint_target_rad[joint];
    float kp = g_arm_task.control.mit_gain[joint].kp;
    float kd = g_arm_task.control.mit_gain[joint].kd;
    bool sent;

    if (!isfinite(target) || !isfinite(kp) || !isfinite(kd))
    {
        return ARM_TASK_ERROR_COMMAND_INVALID;
    }
    if (joint < ARM_DAMIAO_MOTOR_COUNT)
    {
        DM_Motor_MitCommand_t applied;
        sent = DM_Motor_Ctrl(g_arm_dm_bus[joint], &g_arm_task.damiao_motor[joint],
                             target, 0.0f, kp, kd, 0.0f, 0U, &applied) == 0U;
        if (sent)
        {
            target = applied.pos;
            kp = applied.kp;
            kd = applied.kd;
        }
    }
    else
    {
        RS05_Motor_MotionCommand_t applied;
        RS05_Motor_Status_e status = RS05_Motor_ControlMotion(&hfdcan3,
            &g_arm_task.rs05_motor[joint - ARM_JOINT_ROLL3], target, 0.0f, kp, kd, 0.0f, &applied);
        sent = (status == RS05_MOTOR_OK) || (status == RS05_MOTOR_CLAMPED);
        if (sent)
        {
            target = applied.position_rad;
            kp = applied.kp;
            kd = applied.kd;
        }
    }
    if (!sent)
    {
        return ARM_TASK_ERROR_SEND_FAILED;
    }
    g_arm_task.control.applied_target_rad[joint] = target;
    /* 回写驱动限幅/冻结结果，遥控恢复后不回放掉线期间的 Keil 目标修改。 */
    g_arm_task.control.joint_target_rad[joint] = target;
    g_arm_task.control.mit_gain[joint].kp = kp;
    g_arm_task.control.mit_gain[joint].kd = kd;
    g_arm_joint[joint].motion_started = true;
    return ARM_TASK_ERROR_NONE;
}

/** @brief 一轴的诊断/许可/使能确认/运控；返回错误，不锁存或停用其他轴。 */
static ArmTaskError_e arm_task_control_joint(uint32_t joint, const ArmTaskCommand_t *input,
                                           uint32_t now_ms, bool management_due)
{
    const ArmJointFeedback_t *feedback = &g_arm_task.joint_feedback[joint];
    ArmTaskError_e error = arm_task_feedback_status(joint, now_ms);
    uint8_t running_state = joint < ARM_DAMIAO_MOTOR_COUNT ? 1U : 2U;

    if (!input->enabled)
    {
        g_arm_joint[joint].state = ARM_CONTROL_DISABLED;
        g_arm_joint[joint].motion_started = false;
        if (management_due && (arm_task_send_management(joint, false) != ARM_TASK_ERROR_NONE))
        {
            return ARM_TASK_ERROR_SEND_FAILED;
        }
        return error;
    }
    if (error != ARM_TASK_ERROR_NONE)
    {
        /* 恢复后本轴重新对齐并确认使能，不能拿掉线前的目标直接继续。 */
        g_arm_joint[joint].state = ARM_CONTROL_DISABLED;
        g_arm_joint[joint].motion_started = false;
        return error;
    }
    if (g_arm_joint[joint].state == ARM_CONTROL_DISABLED)
    {
        if (((feedback->state != 0U) && (feedback->state != running_state)) || !management_due)
        {
            return ARM_TASK_ERROR_NOT_READY;
        }
        g_arm_task.control.joint_target_rad[joint] = feedback->angle_rad;
        g_arm_joint[joint].enable_sequence = feedback->sequence;
        g_arm_joint[joint].enable_time_ms = now_ms;
        error = arm_task_send_management(joint, true);
        if (error == ARM_TASK_ERROR_NONE)
        {
            g_arm_joint[joint].state = ARM_CONTROL_ENABLING;
        }
        return error;
    }
    if (g_arm_joint[joint].state == ARM_CONTROL_ENABLING)
    {
        /* 只用本次请求之后的新运行反馈确认本轴，不以 HAL_OK 代替使能确认。 */
        if ((feedback->sequence != g_arm_joint[joint].enable_sequence) &&
            (feedback->state == running_state))
        {
            g_arm_joint[joint].state = ARM_CONTROL_ACTIVE;
        }
        else
        {
            if (management_due && (arm_task_send_management(joint, true) != ARM_TASK_ERROR_NONE))
            {
                return ARM_TASK_ERROR_SEND_FAILED;
            }
            return (uint32_t)(now_ms - g_arm_joint[joint].enable_time_ms) > ARM_FEEDBACK_TIMEOUT_MS
                ? ARM_TASK_ERROR_ENABLE_TIMEOUT : ARM_TASK_ERROR_NONE;
        }
    }
    if (feedback->state != running_state)
    {
        g_arm_joint[joint].state = ARM_CONTROL_DISABLED;
        g_arm_joint[joint].motion_started = false;
        return ARM_TASK_ERROR_NOT_READY;
    }
    return arm_task_send_motion(joint, input->freeze_targets);
}

/** @brief 固定八轴逐一处理；任何一轴失败都继续处理后续轴，错误只用于观测/灯效。 */
static void arm_task_control_step(const ArmTaskCommand_t *input, uint32_t now_ms)
{
    uint32_t joint;
    bool any_error = false;
    bool management_due = !g_arm_management_started ||
        (input->enabled != g_arm_previous_enabled) ||
        ((uint32_t)(now_ms - g_arm_management_time_ms) >= ARM_MANAGEMENT_PERIOD_MS);

    g_arm_previous_enabled = input->enabled;
    if (management_due)
    {
        g_arm_management_started = true;
        g_arm_management_time_ms = now_ms;
    }
    for (joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        g_arm_task.motor_error[joint] = arm_task_control_joint(joint, input, now_ms, management_due);
        any_error = any_error || (g_arm_task.motor_error[joint] != ARM_TASK_ERROR_NONE);
    }
    (void)LedSystem_SetFault(LED_SYSTEM_FAULT_ARM_MOTOR_ERROR, any_error);
}
/* END 电机未装齐阶段的独立调试策略。 */

void ArmTask_Run(void)
{
    TickType_t wake_time = xTaskGetTickCount();
    ArmTaskCommand_t input;
    uint32_t now_ms;

    for (;;)
    {
        taskENTER_CRITICAL();
        input = g_arm_input;
        taskEXIT_CRITICAL();
        arm_task_apply_debug_configuration(input.freeze_targets);
        now_ms = arm_task_snapshot_feedback();
        arm_task_control_step(&input, now_ms);
        vTaskDelayUntil(&wake_time, pdMS_TO_TICKS(ARM_TASK_PERIOD_MS));
    }
}
