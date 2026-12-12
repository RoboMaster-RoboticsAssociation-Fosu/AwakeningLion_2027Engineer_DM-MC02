/**
 * @file arm_task.h
 * @brief 新机械臂：六台 DM 与两台 RS05 的 MIT 运控 owner。
 * @note 七轴使用控制层累计角 rad；joint_feedback/target 的 grip 为统一驱动角。
 *       归一化开度和归零状态单列在 gripper 快照，正式USB第8项使用此开度。
 *       原始电机坐标保留在 motor_feedback 中；当前装配阶段各轴独立运行/报错。
 */
#ifndef ARM_TASK_H
#define ARM_TASK_H

#include "DM_Motor.h"
#include "RS05_Motor.h"
#include "pid.h"
#include "arm_gripper.h"
/** Absolute generalized joint efforts; negative opening preserves the local jaw goal. */
typedef struct {
    uint32_t epoch, feedback_ms, revision;
    float nm[7], opening, contact_nm[7]; /* Extra contact effort may be shed at the drive tick. */
} ArmEffortReference_t;

/* First-cycle device observation for an intervention, in generalized joint units. */
typedef struct {
    uint32_t stamp_ms;
    uint8_t axis, kind;
    float measured, boundary;
} ArmMotionTrip_t;
#include <stdbool.h>
#include <stdint.h>

/* H7 编译期选择调试反馈坐标：0=传动换算后，1=原始电机；目标始终为控制层坐标。
 * 仅用于 UART7；正式 USB 始终上传控制侧坐标。 */
#ifndef ARM_DEBUG_RAW_MOTOR_VIEW
#define ARM_DEBUG_RAW_MOTOR_VIEW 0
#endif
#if (ARM_DEBUG_RAW_MOTOR_VIEW != 0) && (ARM_DEBUG_RAW_MOTOR_VIEW != 1)
#error "Unsupported ARM_DEBUG_RAW_MOTOR_VIEW"
#endif

#define ARM_DAMIAO_MOTOR_COUNT 6U
#define ARM_RS05_MOTOR_COUNT 2U

/** @brief 控制输入与反馈契约共用的固定机构顺序。 */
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

/**
 * @brief 编译烧录生效的固定传动配置，不包含电机内部已计入反馈的减速比。
 * @note ratio = 电机输出轴转角 / 机构轴转角，须为正数；reversed 只表达方向。
 *       此表不处理夹爪开度和 Roll3 耦合，不能把 grip 驱动角当作 0~1。
 */
typedef struct
{
    float ratio;
    bool reversed;
    /* 传动比/方向换算后的控制侧角度，单位 rad；RS05使用累计角，不随原始反馈回绕。
     * grip为换算后的驱动轴角，非0~1开度；开度软限位另由夹爪状态机管理。
     * -INFINITY/+INFINITY 表示该端不设限，不代表已完成机械限位标定。
     * 设置驱动器零点会改变控制角基准，必须重新核对这里的两端数值。 */
    float control_min_rad;
    float control_max_rad;
} ArmTransmission_t;

extern const ArmTransmission_t g_arm_transmission[ARM_JOINT_COUNT];

/** @brief H7 本地姿态动作表索引。 */
typedef enum
{
    ARM_LOCAL_POSE_NONE = 0,
    ARM_LOCAL_POSE_INITIAL,
    ARM_LOCAL_POSE_COUNT
} ArmLocalPose_e;

/** @brief 上位机重补观测试验的实际输出模式。 */
typedef enum
{
    ARM_TORQUE_COMBINED = 0,
    ARM_TORQUE_CLOSED_LOOP,
    ARM_TORQUE_GRAVITY_ONLY,
    ARM_TORQUE_CUSTOM_FIRST = 16, /* 16 + four source bits; 0..2 are legacy commands. */
    ARM_TORQUE_CUSTOM_LAST = 31
} ArmTorqueMode_e;

/**
 * @brief 与输入来源无关的控制命令；每个掩码的 bit n 对应第 n 轴。
 * @note 目标、Kp、Kd 只更新置位项，数值须有限；量程统一由电机驱动处理。
 *       zero_request_mask 为一次性标零动作，不检查失能、不暂停运控或修改目标。
 */
typedef struct ArmTaskCommand
{
    bool enabled;
    uint32_t tcp_epoch;
    /* 物理选择会话内独立的附加力矩。单位关节侧 N·m；源时间为 H7 的 HAL tick。 */
    uint32_t host_load_id, host_load_epoch, host_load_stamp, host_load_revision;
    float host_load_nm[7], host_opening;
    bool freeze_targets;
    bool hand_guiding; /* 遥控器选中的手扶模式，由 InputTask 持续发布。 */
    ArmLocalPose_e local_pose;
    bool local_pose_start; /* 新拨动允许重试同一姿态，续帧仅保留选择。 */
    bool gripper_home_start; /* 本地夹爪 HOME 触发，与手臂姿态选择分开消费。 */
    float gripper_stick; /* 归一化 CH1：-1 闭合，0 保持，+1 张开。 */
    uint8_t target_update_mask;
    uint8_t kp_update_mask;
    uint8_t kd_update_mask;
    uint8_t zero_request_mask;
    float joint_target_rad[ARM_JOINT_COUNT];
    /* UART 调参仅传递电机侧 P/D 增益，积分增益在 H7 固定配置。 */
    float kp[ARM_JOINT_COUNT];
    float kd[ARM_JOINT_COUNT];
    bool gripper_request_update;
    bool gripper_lease_valid;
    ArmGripperRequest_t gripper_request;
    bool application_control;
    bool application_lease_valid;
    bool application_request_update;
    bool application_stop;
    bool application_timed_reference; /* 七轴轨迹采样点，完整一帧才可应用。 */
    uint32_t application_trajectory_time_ms;
    float application_velocity_rad_s[7];
    bool application_motor_debug; /* 本次新请求为单电机驱动角；不运行夹爪联动。 */
    bool torque_mode_update;
    ArmTorqueMode_e torque_mode;
    uint32_t application_request_id;
    uint32_t application_session;
} ArmTaskCommand_t;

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

/** @brief 对外发布的观测快照；消费者不依赖电机实例或控制状态机的内部布局。 */
typedef struct
{
    ArmJointFeedback_t joint_feedback[ARM_JOINT_COUNT];
    ArmJointFeedback_t motor_feedback[ARM_JOINT_COUNT]; /* 原始执行层 rad/rad.s^-1/N.m。 */
    ArmMotorLinkState_e motor_link_state[ARM_JOINT_COUNT];
    float applied_target_rad[ARM_JOINT_COUNT];
    float applied_grip_coordinate_rad; /* 最近一次成功向夹爪下发时的 c=g-r。 */
    float friction_torque_nm[ARM_JOINT_COUNT]; /* Joint-side requests before protocol saturation. */
    float inertia_torque_nm[ARM_JOINT_COUNT];
    float gravity_torque_nm[ARM_JOINT_COUNT];
    float closed_loop_torque_nm[ARM_JOINT_COUNT];
    float output_torque_nm[ARM_JOINT_COUNT];
    uint32_t tcp_epoch, tcp_id, tcp_revision;
    uint8_t tcp_flags[4]; /* phase, brake mask, lead-limited, sent-valid mask */
    ArmMotionTrip_t tcp_trip;
    float tcp_sent[8], tcp_cap[8];
    uint32_t host_load_receipt;
    uint8_t host_load_valid, host_load_limited; /* Bit n = physical drive n. */
    float host_load_applied[7], host_load_base_motor[8];
    uint8_t torque_valid_mask;
    ArmTorqueMode_e torque_mode;
    ArmGripperSnapshot_t gripper;
    uint32_t application_request_id;
    uint32_t application_session;
    bool application_timed_reference;
    FaultCode_t application_fault;
    uint32_t application_fault_request_id;
    FaultCode_t motor_error[ARM_JOINT_COUNT];
    bool enabled;
    bool application_lease_valid;
    bool application_accepted;
    bool application_completed;
    uint8_t tx_source_age_ms[8], tx_completion_ms[8]; /* 255: no paired first CAN transmission. */
    uint32_t motor_clock_ms; /**< DWT time sampled alongside the CAN feedback; independent of HAL uptime. */
    uint32_t sample_time_ms; /**< 控制周期原始反馈快照时间，单位 ms。 */
} ArmTaskSnapshot_t;

/** @brief H7逐轴目标插值参数；控制侧rad，与传动比/方向换算后的角度同坐标。 */
typedef struct
{
    float speed_rad_s;
    float acceleration_rad_s2;
} ArmMotionLimit_t;

/** @brief owner 应用控制目标/增益；发送成功后回写驱动限幅结果供观测及冻结。 */
typedef struct
{
    volatile float joint_target_rad[ARM_JOINT_COUNT];
    float rated_motor_torque_nm[ARM_JOINT_COUNT]; /* 电机侧额定输出力矩，N·m。 */
    PidController_t joint_pid[ARM_JOINT_COUNT]; /* 电机侧增益与 ArmTask 独占的 PID 状态。 */
    float applied_target_rad[ARM_JOINT_COUNT];
    /* 运控计算/发帧周期，单位ms，可在Keil逐轴修改；0按1ms处理。
     * 只节流正常运控，不延迟故障检测、失能、使能管理或标零。
     * Roll3/grip联动时使用两者较大值同周期更新；默认全部1ms。 */
    volatile uint32_t period_ms[ARM_JOINT_COUNT];
    volatile bool motion_limit_enabled; /* 是否对普通运动启用速度/加速度插值。 */
    volatile ArmMotionLimit_t motion_limit[ARM_JOINT_COUNT]; /* 速度/加速度只在H7配置，不由USB改写。 */
} ArmTaskControl_t;

/** @brief 固定装配；只有 ArmTask 发送电机命令，CAN ISR 只发布厂商反馈。 */
typedef struct
{
    DM_Motor_Info_t damiao_motor[ARM_DAMIAO_MOTOR_COUNT];
    RS05_Motor_Info_t rs05_motor[ARM_RS05_MOTOR_COUNT];
    ArmJointFeedback_t joint_feedback[ARM_JOINT_COUNT];
    ArmJointFeedback_t motor_feedback[ARM_JOINT_COUNT]; /* 与控制层反馈使用同一接收证据。 */
    ArmMotorLinkState_e motor_link_state[ARM_JOINT_COUNT];
    ArmTaskControl_t control;
    ArmGripper_t gripper;
    FaultCode_t motor_error[ARM_JOINT_COUNT];
} ArmTask_t;

extern ArmTask_t g_arm_task;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief InputTask 发布许可及控制更新；同轴同参数取最新值，标零请求按位合并。
 * @note 内部保护跨任务交接；忽略非有限数值，冻结时丢弃待应用及本次目标更新。
 *       ArmTask 单次消费更新；标零失败不自动重试；失能期间可存目标，
 *       重新使能仍对齐反馈角。NULL 不修改状态，提交不表示电机已执行。
 */
void ArmTask_Notify(const ArmTaskCommand_t *command);
/**
 * @brief 任务上下文原子复制反馈、链路状态及实际下发目标，NULL 不操作。
 * @note 只复制对外契约，内部电机实例和状态机可独立调整；允许调用方已持有临界区。
 */
void ArmTask_ReadSnapshot(ArmTaskSnapshot_t *snapshot);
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
