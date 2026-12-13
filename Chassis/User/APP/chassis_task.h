/**
 ******************************************************************************
 * @file    chassis_task.h
 * @brief   麦轮、履带、四腿和龙门架控制接口。
 ******************************************************************************
 */

#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

#include "DJI_Motor.h"
#include "DM_Motor.h"
#include "Stepper_Motor.h"
#include "pid.h"

#include <stdbool.h>
#include <stdint.h>

/* 0：屏蔽 4340 的手动归零和姿态切换；1：恢复腿控制。 */
#ifndef CHASSIS_LEG_CONTROL_ENABLED
#define CHASSIS_LEG_CONTROL_ENABLED  (1U)
#endif

/* 参数实测前关闭龙门架执行；CAN 查询和反馈不受此开关影响。 */
#ifndef CHASSIS_GANTRY_CONTROL_ENABLED
#define CHASSIS_GANTRY_CONTROL_ENABLED (0U)
#endif

/**
 * @brief 底盘车轮在控制数组中的固定顺序。
 */
typedef enum
{
    CHASSIS_WHEEL_RIGHT_FRONT = 0,
    CHASSIS_WHEEL_LEFT_FRONT,
    CHASSIS_WHEEL_LEFT_BACK,
    CHASSIS_WHEEL_RIGHT_BACK,
    CHASSIS_WHEEL_COUNT
} ChassisWheel_e;

/**
 * @brief CAN3 履带电机顺序；两侧 C620 的硬件 ID 分别为 1、2。
 */
typedef enum
{
    CHASSIS_TRACK_LEFT = 0,
    CHASSIS_TRACK_RIGHT,
    CHASSIS_TRACK_COUNT
} ChassisTrack_e;

/** @brief CAN2 单连杆腿顺序，与四个麦轮的位置对应。 */
typedef enum
{
    CHASSIS_LEG_RIGHT_FRONT = 0,
    CHASSIS_LEG_LEFT_FRONT,
    CHASSIS_LEG_LEFT_BACK,
    CHASSIS_LEG_RIGHT_BACK,
    CHASSIS_LEG_COUNT
} ChassisLeg_e;

/** @brief SW2控制阶段；普通MID->DOWN先下降，自动动作中DOWN立即保护。 */
typedef enum
{
    CHASSIS_CONTROL_LOCKED = 0,
    CHASSIS_CONTROL_HOMING,
    CHASSIS_CONTROL_MID_READY,
    CHASSIS_CONTROL_ACTION,
    CHASSIS_CONTROL_ACTIVE,
    CHASSIS_CONTROL_EXTENDED,
    CHASSIS_CONTROL_MOVE_TO_GROUND,
    CHASSIS_CONTROL_GANTRY_HOMING,
    CHASSIS_CONTROL_STOP
} ChassisControlPhase_e;

/** @brief 动作编号，与每行动作控制的电机通道区分。 */
typedef enum
{
    CHASSIS_ACTION_INITIAL = 0,
    CHASSIS_ACTION_GROUND,
    CHASSIS_ACTION_STEP_UP,
    CHASSIS_ACTION_GANTRY_EXTEND,
    CHASSIS_ACTION_GANTRY_INSTALL,
    CHASSIS_ACTION_GANTRY_RETURN,
    CHASSIS_ACTION_STARTUP /* 首次使能：四腿初始位与龙门架回零分别执行。 */
} ChassisActionId_e;

/** @brief 归零、姿态和龙门架动作共用的执行进度。 */
typedef enum
{
    CHASSIS_LEG_TRANSITION_IDLE = 0,
    CHASSIS_LEG_TRANSITION_RUNNING,
    CHASSIS_LEG_TRANSITION_DONE,
    CHASSIS_LEG_TRANSITION_FAILED
} ChassisLegTransitionStatus_e;

/** @brief 单台电机最近一次归零结果；结束时更新，不门控正常使能和动作。 */
typedef enum
{
    CHASSIS_LEG_HOMING_FAILED = 0,
    CHASSIS_LEG_HOMING_SUCCEEDED
} ChassisLegHomingStatus_e;

#if CHASSIS_LEG_CONTROL_ENABLED
/** @brief 正常腿控制共用的使能/失能记录；实例由底盘任务持有。 */
typedef struct
{
    uint8_t enable_sent_mask;
    uint8_t disable_sent_mask;
    uint8_t target_initialized_mask;
    uint32_t enable_sequence[CHASSIS_LEG_COUNT];
    uint32_t disable_sequence[CHASSIS_LEG_COUNT];
    bool management_started;
    uint32_t management_time_ms;
} ChassisLegManagement_t;

/** @brief 每条腿单向寻找一次；稳定计时清零不重启整次归零。 */
typedef enum
{
    CHASSIS_LEG_HOME_WAIT_ENABLE = 0,
    CHASSIS_LEG_HOME_SEEKING,
    CHASSIS_LEG_HOME_WAIT_ZERO,
    CHASSIS_LEG_HOME_WAIT_DISABLE,
    CHASSIS_LEG_HOME_DONE,
    CHASSIS_LEG_HOME_FAILED
} ChassisLegHomeState_e;

typedef struct
{
    ChassisLegHomeState_e state; /* 仅用于手动归零步骤。 */
    bool feedback_seen;
    bool verifying;
    float target_position_rad; /* 正常控制目标使用电机保存的零位坐标。 */
    float start_position_rad;
    float verify_position_rad;
    uint32_t verify_start_ms;
    uint32_t feedback_sequence;
    uint32_t command_start_ms;
} ChassisLegHome_t;

/** @brief 六个动作通道：前腿、后腿、麦轮、履带、龙门架X/Z。 */
typedef enum
{
    CHASSIS_ACTION_FRONT_ANGLE = 0,
    CHASSIS_ACTION_REAR_ANGLE,
    CHASSIS_ACTION_WHEEL_SPEED,
    CHASSIS_ACTION_TRACK_SPEED,
    CHASSIS_ACTION_GANTRY_X_ANGLE,
    CHASSIS_ACTION_GANTRY_Z_ANGLE,
    CHASSIS_ACTION_TARGET_COUNT
} ChassisActionTarget_e;

/** @brief 按 start_ms 排序；同一组的多段命令不得重叠。 */
typedef struct
{
    ChassisActionTarget_e target;
    float value;       /* 腿、龙门架：输出轴相对零位 rad；麦轮/履带：m/s。 */
    uint32_t start_ms;
    uint32_t move_ms;  /* 角度通道插值时间，或麦轮/履带运行时间。 */
    uint32_t hold_ms;  /* 角度通道终点跟踪时间；麦轮/履带通常填0。 */
} ChassisActionCommand_t;

typedef struct
{
    const ChassisActionCommand_t *command;
    float start_position_rad[2];
    bool finished;
} ChassisActionChannel_t;

/** @brief 动作执行进度、各通道插值和行走PID标记。 */
typedef struct
{
    const ChassisActionCommand_t *commands;
    uint32_t command_count;
    uint32_t next_command;
    uint32_t start_ms;
    uint32_t duration_ms;
    ChassisActionChannel_t channel[CHASSIS_ACTION_TARGET_COUNT];
    float wheel_speed_m_s;
    float track_speed_m_s;
    float leg_velocity_rad_s[CHASSIS_LEG_COUNT];
    bool wheel_pid_active;
    bool track_pid_active;
} ChassisAction_t;

/** @brief 自动动作共用的使能、启动与下降失能记录。 */
typedef struct
{
    bool active;
    bool motion_finished;
    ChassisControlPhase_e phase;
    ChassisActionId_e action; /* 开始时锁存，执行期间不随新请求改变。 */
    uint32_t phase_start_ms;
    uint32_t disable_start_ms;
} ChassisLegTransition_t;
#endif

/** @brief 本周期电机反馈快照，四腿与龙门架共用。 */
typedef struct
{
    float position_rad;
    float velocity_rad_s;
    float torque_nm;
    DM_Motor_State_e state;
    uint32_t sequence;
    bool fresh;
    bool valid; /* 及时收到反馈，且位置、速度数值有效。 */
} ChassisLegFeedback_t;

/** @brief 外部位置PD参数；四腿和Z轴可分别在Watch调整。 */
typedef struct
{
    volatile float kp; /* 比例增益，N·m/rad。 */
    volatile float kd; /* 阻尼增益，N·m·s/rad。 */
} ChassisLegPdParam_t;

typedef enum
{
    CHASSIS_GANTRY_X = 0,
    CHASSIS_GANTRY_Z,
    CHASSIS_GANTRY_AXIS_COUNT
} ChassisGantryAxis_e;

/** @brief 四腿柔顺参数；力矩上限未配置时继续使用原 PD。 */
typedef struct
{
    ChassisLegPdParam_t pd;
    float ki;
    float soft_angle_rad;
    float edge_kp;
    float max_torque_nm;
} ChassisLegSuspensionParam_t;

typedef struct
{
    float support_nm[CHASSIS_LEG_COUNT];
    float previous_target[CHASSIS_LEG_COUNT];
    float stable_s;
    float blend;
    uint32_t last_tick;
    bool ready;
} ChassisLegSuspensionState_t;

/**
 * @brief 底盘固定实例；各 CAN 反馈仅由对应 ISR 更新，控制由 ChassisTask 持有。
 */
typedef struct
{
    /* CAN1：麦轮。 */
    DJI_Motor_Info_t wheel_motor[CHASSIS_WHEEL_COUNT];
    PidController_t wheel_speed_pid[CHASSIS_WHEEL_COUNT];
    float wheel_speed_reference_rpm[CHASSIS_WHEEL_COUNT];

    /* CAN2：四腿。 */
    ChassisLegPdParam_t leg_pd[CHASSIS_LEG_COUNT];
    DM_Motor_Info_t leg_motor[CHASSIS_LEG_COUNT];
    /* 最近成功入队帧的 MIT 力矩字段（经协议限幅），不是电机实际输出力矩。 */
    float leg_submitted_torque_nm[CHASSIS_LEG_COUNT];
    volatile ChassisLegHomingStatus_e leg_homing_status[CHASSIS_LEG_COUNT]; /* 各台分别记录：0 失败，1 成功。 */
    volatile bool leg_fault; /* 运行故障只失能腿组；新的 MID->UP 才允许恢复。 */
    volatile bool leg_suspension_enabled; /* Input 选择，底盘仅在 ACTIVE 阶段接入。 */
    ChassisLegSuspensionParam_t leg_suspension[CHASSIS_LEG_COUNT];
    ChassisLegSuspensionState_t leg_suspension_state;

    /* CAN3：履带。 */
    DJI_Motor_Info_t track_motor[CHASSIS_TRACK_COUNT];
    PidController_t track_speed_pid[CHASSIS_TRACK_COUNT];
    float track_speed_reference_rpm[CHASSIS_TRACK_COUNT];

    /* 龙门架：X在CAN3，Z在CAN2。 */
    Stepper_Motor_Info_t gantry_x_motor; /* CAN3，地址3。 */
    DM_Motor_Info_t gantry_z_motor;      /* CAN2，ID5。 */
    ChassisLegPdParam_t gantry_z_pd;
    float gantry_target_position_rad[CHASSIS_GANTRY_AXIS_COUNT];
    float gantry_target_velocity_rad_s[CHASSIS_GANTRY_AXIS_COUNT];
    volatile float gantry_x_manual_speed_rad_s; /* Input发布的X轴手动速度请求。 */
    volatile bool gantry_feedback_ready[CHASSIS_GANTRY_AXIS_COUNT];
    volatile ChassisLegHomingStatus_e gantry_homing_status[CHASSIS_GANTRY_AXIS_COUNT];
    bool gantry_enabled; /* 遥控离线保持使能意图，不触发回零或失能。 */
    volatile bool gantry_fault;
    volatile ChassisLegTransitionStatus_e gantry_transition_status;

    volatile ChassisLegTransitionStatus_e leg_transition_status;
    /* 本次阶段执行过一次后发布，供 input 确认完成结果属于本次请求。 */
    volatile ChassisControlPhase_e applied_phase;
    volatile ChassisActionId_e requested_action; /* input 写入，底盘在动作开始时读取。 */
} ChassisTask_t;

/**
 * @brief 底盘任务实例。
 * @note 反馈由 ISR 发布；PID/PD 参数可在调试器修改；控制目标由 ChassisTask 更新。
 */
extern ChassisTask_t g_chassis;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 接收 CAN1 中断转发的四个 M3508 反馈帧。
 * @param identifier 经典 CAN 标准标识符。
 * @param data 8 字节反馈数据。
 * @param data_len HAL FDCAN DLC 编码。
 */
void ChassisTask_OnCan1Rx(uint32_t identifier,
                          uint8_t *data,
                          uint32_t data_len);

/** @brief 分发CAN2四腿/Z轴反馈；校验CAN ID和负载内电机ID。 */
void ChassisTask_OnCan2Rx(uint32_t identifier,
                          const uint8_t *data,
                          uint32_t data_len);

/** @brief 分发CAN3履带反馈；步进扩展帧由BSP交给步进驱动解析。 */
void ChassisTask_OnCan3Rx(uint32_t identifier,
                          uint8_t *data,
                          uint32_t data_len);

#if CHASSIS_LEG_CONTROL_ENABLED
bool ChassisAction_IsGantry(ChassisActionId_e action);
/** @brief 查找动作表并返回条数；输出指针可传 NULL，空表或无效编号返回 0。 */
uint32_t ChassisAction_Get(ChassisActionId_e action,
                          const ChassisActionCommand_t **commands);
#endif

/**
 * @brief 发布 input 选择的底盘控制阶段。
 * @note 底盘按任务周期独立推进已启动的自动流程。
 */
void ChassisTask_Notify(ChassisControlPhase_e phase);

/**
 * @brief 运行底盘控制任务生命周期。
 * @note 调用者必须是 chassisTask 对应的 FreeRTOS 线程；函数正常运行时不返回。
 */
void ChassisTask_Run(void);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_TASK_H */
