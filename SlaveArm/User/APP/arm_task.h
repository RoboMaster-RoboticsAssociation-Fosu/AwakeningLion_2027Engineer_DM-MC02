/**
 * @file arm_task.h
 * @brief 新机械臂：六台 DM 与两台 RS05 的 MIT 运控 owner。
 * @note 输出轴角度 rad，正方向沿用电机；当前装配调试阶段各轴独立运行/报错。
 */
#ifndef ARM_TASK_H
#define ARM_TASK_H

#include "DM_Motor.h"
#include "RS05_Motor.h"
#include <stdbool.h>
#include <stdint.h>

#define ARM_DAMIAO_MOTOR_COUNT 6U
#define ARM_RS05_MOTOR_COUNT 2U

/** @brief 固定机构顺序供控制、Keil 调参与 DebugLink 命名观测使用。 */
typedef enum
{
    ARM_JOINT_YAW = 0,
    ARM_JOINT_PITCH1,
    ARM_JOINT_ROLL1,
    ARM_JOINT_PITCH2,
    ARM_JOINT_ROLL2,
    ARM_JOINT_PITCH3,
    ARM_JOINT_ROLL3,
    ARM_JOINT_GRIP,
    ARM_JOINT_COUNT
} ArmJoint_e;

/** @brief 输入任务只负责输出许可与 RC 掉线的目标冻结。 */
typedef struct
{
    bool enabled;
    bool freeze_targets;
} ArmTaskCommand_t;

/** @brief DebugLink 允许逐轴设置的调试参数；不包含电机使能。 */
typedef enum
{
    ARM_DEBUG_TARGET_RAD = 0,
    ARM_DEBUG_KP,
    ARM_DEBUG_KD,
    ARM_DEBUG_PARAMETER_COUNT
} ArmDebugParameter_e;

/** @brief 电机内部运控增益，在 arm_task.c 设置初值，可通过 DebugLink/Keil 调整。 */
typedef struct
{
    float kp; /* N.m/rad */
    float kd; /* N.m.s/rad */
} ArmMitGain_t;

/** @brief owner 在临界区提取的运动反馈，不把厂商不同状态码混为一谈。 */
typedef struct
{
    float angle_rad;
    float velocity_rad_s;
    float torque_nm;
    uint32_t received_time_ms;
    uint32_t sequence;
    uint8_t state;
    bool valid;
    bool fault;
} ArmJointFeedback_t;

typedef enum
{
    ARM_MOTOR_LINK_UNKNOWN = 0,
    ARM_MOTOR_LINK_ONLINE,
    ARM_MOTOR_LINK_OFFLINE,
    ARM_MOTOR_LINK_DISABLED,
    ARM_MOTOR_LINK_ENABLED,
    ARM_MOTOR_LINK_ERROR
} ArmMotorLinkState_e;

/** @brief 单轴诊断结果；仅用于观测，不锁存或阻断其他轴。 */
typedef enum
{
    ARM_TASK_ERROR_NONE = 0,
    ARM_TASK_ERROR_MOTOR_LOST,
    ARM_TASK_ERROR_MOTOR_FAULT,
    ARM_TASK_ERROR_NOT_READY,
    ARM_TASK_ERROR_COMMAND_INVALID,
    ARM_TASK_ERROR_SEND_FAILED,
    ARM_TASK_ERROR_ENABLE_TIMEOUT
} ArmTaskError_e;

/** @brief owner 应用调试目标/增益；发送成功后回写驱动限幅结果供观测及冻结。 */
typedef struct
{
    volatile float joint_target_rad[ARM_JOINT_COUNT];
    volatile ArmMitGain_t mit_gain[ARM_JOINT_COUNT];
    float applied_target_rad[ARM_JOINT_COUNT];
} ArmTaskControl_t;

/** @brief 固定装配；只有 ArmTask 发送电机命令，CAN ISR 只发布厂商反馈。 */
typedef struct
{
    DM_Motor_Info_t damiao_motor[ARM_DAMIAO_MOTOR_COUNT];
    RS05_Motor_Info_t rs05_motor[ARM_RS05_MOTOR_COUNT];
    ArmJointFeedback_t joint_feedback[ARM_JOINT_COUNT];
    ArmMotorLinkState_e motor_link_state[ARM_JOINT_COUNT];
    ArmTaskControl_t control;
    ArmTaskError_e motor_error[ARM_JOINT_COUNT];
} ArmTask_t;

extern ArmTask_t g_arm_task;

#ifdef __cplusplus
extern "C" {
#endif

/** @brief InputTask 发布许可快照；任务上下文调用，内部保护跨任务复制。 */
void ArmTask_Notify(const ArmTaskCommand_t *command);
/**
 * @brief 任务上下文提交有限调试数值，ArmTask 下一周期应用；同轴同参数取最新值。
 * @return 请求被接纳时为 true；非法参数、非有限值或冻结期间的目标请求返回 false。
 *         true 仅表示已排队，不表示电机已执行。
 * @note 量程由驱动限幅；遥控掉线冻结时丢弃目标修改，Kp/Kd 仍可更新。
 *       失能期间可存目标，但重新使能仍将目标对齐反馈角；不提供使能入口。
 */
bool ArmTask_SetDebugValue(ArmJoint_e joint, ArmDebugParameter_e parameter, float value);
/** @brief CAN1/2/3 的统一接收边界；完整 HAL 帧头用于区分厂商与帧类型。 */
void ArmTask_OnCanRx(FDCAN_HandleTypeDef *hcan,
                      const FDCAN_RxHeaderTypeDef *header,
                      const uint8_t *data, uint32_t data_length);
/** @brief 1 ms 生命周期：输入/反馈快照 → 逐轴许可/使能确认/运控及报错 → 等待。 */
void ArmTask_Run(void);

#ifdef __cplusplus
}
#endif
#endif /* ARM_TASK_H */
