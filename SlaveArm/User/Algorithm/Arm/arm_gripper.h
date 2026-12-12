/**
 * @file arm_gripper.h
 * @brief Roll3/丝杆夹爪联合坐标与有界标定状态机；纯计算，不访问电机或 RTOS。
 * @note r 为控制层 Roll3 rad，g 为反向/传动换算后的夹爪驱动 rad，c=g-r。
 *       开度 u=(c-c_closed)/travel_rad；电机原始角增大 8.6 rad 对应当前 travel=-8.6。
 */
#ifndef ARM_GRIPPER_H
#define ARM_GRIPPER_H

#include <stdbool.h>
#include <stdint.h>
#include "fault_code.h"

typedef enum
{
    ARM_GRIPPER_NONE = 0,
    ARM_GRIPPER_STOP,
    ARM_GRIPPER_JOG,
    ARM_GRIPPER_CAPTURE_CLOSED,
    ARM_GRIPPER_CAPTURE_OPEN, /* 保留动作编号；不再支持测量全开行程。 */
    ARM_GRIPPER_OPENING,
    ARM_GRIPPER_HOME,
    ARM_GRIPPER_ROLL,
    ARM_GRIPPER_DRIVE_TARGET
} ArmGripperAction_e;

typedef enum
{
    ARM_GRIPPER_IDLE = 0,
    ARM_GRIPPER_MOVING,
    ARM_GRIPPER_SEEKING,
    ARM_GRIPPER_LEVELING,
    ARM_GRIPPER_STOPPING,
    ARM_GRIPPER_DONE,
    ARM_GRIPPER_FAILED
} ArmGripperPhase_e;

/** @brief 一次请求；id 标识用户动作，重复发送同一 id 只续租，不重启动作。 */
typedef struct
{
    ArmGripperAction_e action;
    uint32_t id;
    float value;                  /* JOG: 正向张开行程；OPENING: u；DRIVE_TARGET: g；定时ROLL: 保持坐标c。 */
    float speed_rad_s;            /* 标定点动的 c 速度幅值；开度动作也使用该限速。 */
    float acceleration_rad_s2;
    float roll_target_rad;
    bool roll_update;
    bool timed_roll; /* 上游只提供定时 Roll3；H7 持有开合坐标与速度。 */
    float roll_velocity_rad_s;
    /* 自动归零单次参数：速度、加速度、夹持力矩差、接触力矩/速度、最大行程、回水平速度。 */
    bool home_parameters_present;
    float home_parameters[7];
    uint32_t home_contact_duration_ms;
    uint32_t home_timeout_ms;
} ArmGripperRequest_t;

/** @brief 来自同一 owner 周期的真实两轴反馈，valid 包含新鲜度与圈数连续性。 */
typedef struct
{
    float roll_rad;
    float roll_velocity_rad_s;
    float drive_rad;
    float drive_velocity_rad_s;
    float closing_torque_nm;      /* 已换算为“沿闭合方向为正”的电机侧反馈力矩。 */
    uint32_t sequence;
    bool valid;
    bool ready;
} ArmGripperFeedback_t;

/** @brief 对外观测；原始驱动角和开度独立，未归零时 opening 为 NaN。 */
typedef struct
{
    ArmGripperPhase_e phase;
    FaultCode_t fault_code;
    uint32_t request_id;
    bool active;                  /* true: owner 使用本状态机的两轴目标和限力。 */
    bool homed;
    float opening;
    float closed_coordinate_rad;
    float roll_target_rad;
    float drive_target_rad;
    float opposing_torque_limit_nm; /* 开合坐标 c 上的力矩差上限，N·m；0 表示不启用。 */
    float configured_travel_rad;
    bool home_configured;
    /* 临时归零诊断：定位接触判定失败后移除，值为状态机实际使用的量。 */
    float home_closing_torque_nm;
    float home_relative_speed_rad_s;
    uint32_t home_contact_elapsed_ms;
    uint32_t home_contact_flags; /* bit0=力矩满足，bit1=速度满足，bit2=计时中。 */
} ArmGripperSnapshot_t;

/** @brief 固定单实例的私有运行状态；ArmTask 持有，不直接发布给上位机。 */
typedef struct
{
    /* 编译配置；未测量项为 0/NaN 时，相应动作明确拒绝，不代入假定标定。 */
    float travel_rad;             /* c_closed 到物理全开 c 的带符号行程。 */
    float home_speed_rad_s;       /* 开合驱动坐标速度幅值。 */
    float home_acceleration_rad_s2;
    float grip_torque_limit_nm;   /* 夹爪丝杠电机的力矩差上限（夹持力），N·m；Roll3 不套用。 */
    float contact_torque_nm;      /* 夹爪电机沿闭合方向的反馈力矩阈值。 */
    float contact_speed_rad_s;    /* |dg-dr| 停转判据。 */
    float home_max_travel_rad;
    float level_speed_rad_s;      /* 回最近水平候选时的 Roll3 关节速度。 */
    uint32_t contact_duration_ms;
    uint32_t home_timeout_ms;
    ArmGripperSnapshot_t view;
    ArmGripperAction_e action;
    float coordinate_target_rad;
    float goal_coordinate_rad;
    float goal_roll_rad;
    float coordinate_velocity_rad_s;
    float roll_velocity_rad_s;
    float speed_rad_s;
    float acceleration_rad_s2;
    float search_start_rad;
    uint32_t start_time_ms;
    uint32_t last_time_ms;
    uint32_t contact_start_ms;
    uint32_t contact_sequence;
    bool contact_started;
    bool home_sequence;
    bool timed_roll;
    bool time_initialized;
} ArmGripper_t;

/**
 * @brief 许可/反馈 → 新请求 → 速度与加速度受限目标 → 归零及完成反馈。
 * @note request=NULL 表示无新请求；id=0 为 H7 一次性动作，非零编号用于上位机去重。
 *       lease_valid=false 取消旧动作并减速保持。
 *       失能、反馈失效立即撤销状态机输出；重新使能不会重放旧 id。
 */
void ArmGripper_Observe(ArmGripper_t *gripper, const ArmGripperFeedback_t *feedback);

/** Advance the local gripper state machine. */
void ArmGripper_Step(ArmGripper_t *gripper,
                     const ArmGripperRequest_t *request, const ArmGripperFeedback_t *feedback,
                     bool enabled, bool lease_valid, bool motion_limit_enabled, uint32_t now_ms);

/** @brief 取消旧动作并清速度/接触状态；保留已建立的闭合基准。
 *  @note 正在进行的自动寻零被打断时仍失效；同一动作id不会在反馈恢复后重放。
 */
void ArmGripper_CancelMotion(ArmGripper_t *gripper, FaultCode_t reason);

/** @brief 原始标零/调试直控或发送失败使软件基准失效；不调用电机内部标零。 */
void ArmGripper_Invalidate(ArmGripper_t *gripper, FaultCode_t reason);

/** @brief 已校验有限输入的梯形目标采样；stop=true 取消旧目标并以 acceleration 制动。 */
float ArmMotion_Advance(float position, float *velocity, float goal,
                         float speed, float acceleration, float dt, bool stop);

#endif /* ARM_GRIPPER_H */
