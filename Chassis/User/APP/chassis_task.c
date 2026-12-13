/**
 ******************************************************************************
 * @file    chassis_task.c
 * @brief   麦轮、履带、四腿和龙门架控制。
 *
 * 控制链路：
 * 遥控阶段：遥控快照 -> 麦轮解算/履带速度映射 -> 六路速度 PID -> CAN1/CAN3。
 * 归零阶段：四腿或龙门架各轴独立寻位 -> 设零 -> 失能确认。
 * 正常阶段：四腿/Z轴使用外部PD，X轴使用驱动板位置闭环。
 * CAN1=四麦轮，CAN2=四腿/Z轴，CAN3=履带/X轴。
 ******************************************************************************
 */

#include "chassis_task.h"

#include "FreeRTOS.h"
#include "DJI_Motor.h"
#include "Remote_Control.h"
#include "rc_system.h"
#include "bsp_dwt.h"
#include "cmsis_os2.h"
#include "fdcan.h"
#include "pid.h"
#include "stm32h7xx_hal.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

/* 控制周期、反馈时效及任务通知 */
/* 1 ms Tick 下每轮计划间隔为 2 Tick；PID 和遥控腿步长采用 2 ms 周期。 */
#define CHASSIS_TASK_FREQUENCY_HZ 500U
#define CHASSIS_TASK_PERIOD_S (1.0F / CHASSIS_TASK_FREQUENCY_HZ)
#define CHASSIS_MOTOR_FEEDBACK_TIMEOUT_MS (50U)
#define CHASSIS_LEG_MANAGEMENT_PERIOD_MS (20U)
#define CHASSIS_TASK_NOTIFY_WAKE (1UL << 0U)
#define CHASSIS_TASK_NOTIFY_MASK CHASSIS_TASK_NOTIFY_WAKE

/* M3508 速度与减速比 */
#define CHASSIS_MAX_LINEAR_SPEED_MPS (2.0F)
#define CHASSIS_MAX_ROTATION_SPEED_RAD_S (1.75F)
#define CHASSIS_MAX_TRACK_SPEED_MPS (1.3F)
#define CHASSIS_M3508_REDUCTION_RATIO (19.0F)

/* 2027 底盘尺寸，单位 m */
#define CHASSIS_WHEELBASE_M (0.440F)
#define CHASSIS_TRACK_WIDTH_M (0.464F)
#define CHASSIS_WHEEL_CIRCUMFERENCE_M (0.487F)
#define CHASSIS_TRACK_DRIVE_RADIUS_M (0.044F)

/* 腿角度相对机械零位；下限 0°，活动上限供遥控和归零搜索共用 */
#define CHASSIS_LEG_FRONT_MAX_ANGLE_RAD (200.0F * 0.0174532925F)
#define CHASSIS_LEG_REAR_MAX_ANGLE_RAD (160.0F * 0.0174532925F)
#define CHASSIS_LEG_REMOTE_MAX_SPEED_RAD_S (108.0F * 0.0174532925F) /* 满杆 108°/s */
#define CHASSIS_LEG_FRONT_INITIAL_ANGLE_RAD (93.0F * 0.0174532925F)
#define CHASSIS_LEG_REAR_INITIAL_ANGLE_RAD (25.0F * 0.0174532925F)
#define CHASSIS_LEG_FRONT_GROUND_ANGLE_RAD (3.0F * 0.0174532925F)
#define CHASSIS_LEG_REAR_GROUND_ANGLE_RAD (15.0F * 0.0174532925F)

/* 四腿归零参数 */
#define CHASSIS_LEG_FRONT_HOMING_TORQUE_NM (4.0F)
#define CHASSIS_LEG_REAR_HOMING_TORQUE_NM (4.5F)
#define CHASSIS_LEG_HOMING_SPEED_LIMIT_RAD_S (45.0F * 0.0174532925F) /* 45°/s */
#define CHASSIS_LEG_HOME_ALL_MASK ((1U << CHASSIS_LEG_COUNT) - 1U)

/* 步进每20ms查询一次系统状态，完整回复沿用电机50ms反馈超时。 */
#define CHASSIS_STEPPER_PERIOD_MS (20U)
#define CHASSIS_GANTRY_X_HOMING_DIRECTION (1)
#ifndef CHASSIS_GANTRY_X_HOMING_SPEED_RAD_S
#define CHASSIS_GANTRY_X_HOMING_SPEED_RAD_S (0.0F)
#endif
#define CHASSIS_GANTRY_Z_HOMING_DIRECTION (1.0F)
#ifndef CHASSIS_GANTRY_Z_HOMING_TORQUE_NM
#define CHASSIS_GANTRY_Z_HOMING_TORQUE_NM (0.0F)
#endif

/* 电机实例与任务状态 */
ChassisTask_t g_chassis = {
    .applied_phase = CHASSIS_CONTROL_LOCKED,
    .wheel_motor = {
        [CHASSIS_WHEEL_RIGHT_FRONT] = {
            .Motor_Type = DJI_M3508,
            .ID_Set = {
                .RxIdentifier = Chassis_3508_Motor1_RxID,
            },
        },
        [CHASSIS_WHEEL_LEFT_FRONT] = {
            .Motor_Type = DJI_M3508,
            .ID_Set = {
                .RxIdentifier = Chassis_3508_Motor2_RxID,
            },
        },
        [CHASSIS_WHEEL_LEFT_BACK] = {
            .Motor_Type = DJI_M3508,
            .ID_Set = {
                .RxIdentifier = Chassis_3508_Motor3_RxID,
            },
        },
        [CHASSIS_WHEEL_RIGHT_BACK] = {
            .Motor_Type = DJI_M3508,
            .ID_Set = {
                .RxIdentifier = Chassis_3508_Motor4_RxID,
            },
        },
    },
    .wheel_speed_pid = {
        [CHASSIS_WHEEL_RIGHT_FRONT] = {
            .kp = 10.0F,
            .ki = 0.0F,
            .kd = 0.0F,
            .mode = PID_POSITIONAL_MODE,
            .improvement_flags = PID_IMPROVEMENT_OUTPUT_LIMIT,
            .improvement = {
                .output_min = -(float)DJI_C620_CURRENT_COMMAND_MAX,
                .output_max = (float)DJI_C620_CURRENT_COMMAND_MAX,
            },
            .initialized = true,
            .last_status = PID_STATUS_OK,
        },
        [CHASSIS_WHEEL_LEFT_FRONT] = {
            .kp = 10.0F,
            .ki = 0.0F,
            .kd = 0.0F,
            .mode = PID_POSITIONAL_MODE,
            .improvement_flags = PID_IMPROVEMENT_OUTPUT_LIMIT,
            .improvement = {
                .output_min = -(float)DJI_C620_CURRENT_COMMAND_MAX,
                .output_max = (float)DJI_C620_CURRENT_COMMAND_MAX,
            },
            .initialized = true,
            .last_status = PID_STATUS_OK,
        },
        [CHASSIS_WHEEL_LEFT_BACK] = {
            .kp = 10.0F,
            .ki = 0.0F,
            .kd = 0.0F,
            .mode = PID_POSITIONAL_MODE,
            .improvement_flags = PID_IMPROVEMENT_OUTPUT_LIMIT,
            .improvement = {
                .output_min = -(float)DJI_C620_CURRENT_COMMAND_MAX,
                .output_max = (float)DJI_C620_CURRENT_COMMAND_MAX,
            },
            .initialized = true,
            .last_status = PID_STATUS_OK,
        },
        [CHASSIS_WHEEL_RIGHT_BACK] = {
            .kp = 10.0F,
            .ki = 0.0F,
            .kd = 0.0F,
            .mode = PID_POSITIONAL_MODE,
            .improvement_flags = PID_IMPROVEMENT_OUTPUT_LIMIT,
            .improvement = {
                .output_min = -(float)DJI_C620_CURRENT_COMMAND_MAX,
                .output_max = (float)DJI_C620_CURRENT_COMMAND_MAX,
            },
            .initialized = true,
            .last_status = PID_STATUS_OK,
        },
    },
#if CHASSIS_LEG_CONTROL_ENABLED
    .leg_motor = {
        [CHASSIS_LEG_RIGHT_FRONT] = DM_MOTOR_CREATE(Mit_mode, DM_J4340, 0x01U, 0x11U),
        [CHASSIS_LEG_LEFT_FRONT] = DM_MOTOR_CREATE(Mit_mode, DM_J4340, 0x02U, 0x12U),
        [CHASSIS_LEG_LEFT_BACK] = DM_MOTOR_CREATE(Mit_mode, DM_J4340, 0x03U, 0x13U),
        [CHASSIS_LEG_RIGHT_BACK] = DM_MOTOR_CREATE(Mit_mode, DM_J4340, 0x04U, 0x14U),
    },
    /* 四条腿的外部 PD 参数彼此独立；数值是待实机调整的测试起点。 */
    .leg_pd = {
        [CHASSIS_LEG_RIGHT_FRONT] = {.kp = 150.0F, .kd = 2.0F},
        [CHASSIS_LEG_LEFT_FRONT] = {.kp = 150.0F, .kd = 2.0F},
        [CHASSIS_LEG_LEFT_BACK] = {.kp = 150.0F, .kd = 2.0F},
        [CHASSIS_LEG_RIGHT_BACK] = {.kp = 150.0F, .kd = 2.0F},
    },
    /* 待调初值：{kp, kd}、ki、软区 rad、边界刚度、工作力矩上限 N·m。 */
    /* 上限 0 表示未配置，不接入悬挂；其余数值未经实机验证。 */
    .leg_suspension_enabled = false,
    .leg_suspension = {
        {{50.0F, 0.5F}, 5.0F, 35.0F * 0.0174532925F, 50.0F, 15.0F},
        {{50.0F, 0.5F}, 5.0F, 35.0F * 0.0174532925F, 50.0F, 15.0F},
        {{80.0F, 0.5F}, 5.0F, 10.0F * 0.0174532925F, 70.0F, 17.0F},
        {{80.0F, 0.5F}, 5.0F, 10.0F * 0.0174532925F, 70.0F, 17.0F},
    },
    .leg_homing_status = {CHASSIS_LEG_HOMING_FAILED},
    .leg_fault = false,
    .leg_transition_status = CHASSIS_LEG_TRANSITION_IDLE,
#endif
    .track_motor = {
        [CHASSIS_TRACK_LEFT] = {
            .Motor_Type = DJI_M3508,
            .ID_Set = {.RxIdentifier = Chassis_3508_Motor1_RxID},
        },
        [CHASSIS_TRACK_RIGHT] = {
            .Motor_Type = DJI_M3508,
            .ID_Set = {.RxIdentifier = Chassis_3508_Motor2_RxID},
        },
    },
    .track_speed_pid = {
        [CHASSIS_TRACK_LEFT] = {
            .kp = 10.0F,
            .mode = PID_POSITIONAL_MODE,
            .improvement_flags = PID_IMPROVEMENT_OUTPUT_LIMIT,
            .improvement = {
                .output_min = -(float)DJI_C620_CURRENT_COMMAND_MAX,
                .output_max = (float)DJI_C620_CURRENT_COMMAND_MAX,
            },
            .initialized = true,
            .last_status = PID_STATUS_OK,
        },
        [CHASSIS_TRACK_RIGHT] = {
            .kp = 10.0F,
            .mode = PID_POSITIONAL_MODE,
            .improvement_flags = PID_IMPROVEMENT_OUTPUT_LIMIT,
            .improvement = {
                .output_min = -(float)DJI_C620_CURRENT_COMMAND_MAX,
                .output_max = (float)DJI_C620_CURRENT_COMMAND_MAX,
            },
            .initialized = true,
            .last_status = PID_STATUS_OK,
        },
    },
    .gantry_x_motor = {.Set = {
        .motor_Addr = STEPPER_MOTOR_ADDR,
        .pulses_per_rev = 3200U, /* MotType=1.8°、MStep=16：360/1.8*16。 */
    }},
    .gantry_z_motor = DM_MOTOR_CREATE(Mit_mode, DM_J4310, 0x05U, 0x15U),
    .gantry_z_pd = {.kp = 150.0F, .kd = 2.0F},
};

static osThreadId_t g_chassis_task_thread = NULL;
static volatile ChassisControlPhase_e g_chassis_requested_phase =
    CHASSIS_CONTROL_LOCKED;

#if CHASSIS_LEG_CONTROL_ENABLED
static ChassisLegManagement_t g_chassis_leg_management;
static ChassisLegHome_t g_chassis_leg_home[CHASSIS_LEG_COUNT];
static ChassisLegTransition_t g_chassis_leg_transition;
static ChassisAction_t g_chassis_action;
#if CHASSIS_GANTRY_CONTROL_ENABLED
static uint8_t g_chassis_gantry_enable_sent;
static uint8_t g_chassis_gantry_target_initialized;
static uint32_t g_chassis_gantry_enable_sequence[CHASSIS_GANTRY_AXIS_COUNT];
static uint32_t g_chassis_gantry_management_ms;
static uint32_t g_chassis_gantry_position_ms;
static uint32_t g_chassis_gantry_start_ms;
static ChassisLegHome_t g_chassis_gantry_home[CHASSIS_GANTRY_AXIS_COUNT];
static ChassisAction_t g_chassis_gantry_action;
static ChassisLegTransition_t g_chassis_gantry_transition;
static volatile bool g_chassis_gantry_stop_requested;
static bool g_chassis_gantry_x_speed_mode;
#endif
/* 上电、归零或着地后保持失能，等待 MID->UP 确认使能并回初始位。 */
static bool g_chassis_legs_disabled = true;
static uint32_t g_chassis_leg_homing_start_ms;

/* 动作参数表：控制组、目标值、开始时间、运动时间、终点跟踪时间。 */
static const ChassisActionCommand_t g_chassis_initial_action[] = {
    {CHASSIS_ACTION_FRONT_ANGLE, CHASSIS_LEG_FRONT_INITIAL_ANGLE_RAD, 0U, 800U, 300U},
    {CHASSIS_ACTION_REAR_ANGLE, CHASSIS_LEG_REAR_INITIAL_ANGLE_RAD, 0U, 800U, 300U},
};

static const ChassisActionCommand_t g_chassis_ground_action[] = {
    {CHASSIS_ACTION_FRONT_ANGLE, CHASSIS_LEG_FRONT_GROUND_ANGLE_RAD, 0U, 1400U, 300U},
    {CHASSIS_ACTION_REAR_ANGLE, CHASSIS_LEG_REAR_GROUND_ANGLE_RAD, 0U, 1400U, 300U},
};

/* 在末尾标记前填写动作，单位和其余角度通道一样为rad，按start_ms排序。 */
static const ChassisActionCommand_t g_chassis_gantry_extend_action[] = {
    {CHASSIS_ACTION_TARGET_COUNT, 0.0F, 0U, 0U, 0U},
};
static const ChassisActionCommand_t g_chassis_gantry_install_action[] = {
    {CHASSIS_ACTION_TARGET_COUNT, 0.0F, 0U, 0U, 0U},
};
static const ChassisActionCommand_t g_chassis_gantry_return_action[] = {
    {CHASSIS_ACTION_TARGET_COUNT, 0.0F, 0U, 0U, 0U},
};

// // 快速
// static const ChassisActionCommand_t g_chassis_step_up_action[] = {
//     {CHASSIS_ACTION_FRONT_ANGLE, 8.0F * 0.0174532925F, 0U, 400U, 100U},
//     {CHASSIS_ACTION_WHEEL_SPEED, 1.2F, 100U, 1300U, 0U},
//     {CHASSIS_ACTION_TRACK_SPEED, 1.2F, 100U, 1300U, 0U},
//     {CHASSIS_ACTION_REAR_ANGLE, 100.0F * 0.0174532925F, 270U, 270U, 10U},
//     {CHASSIS_ACTION_REAR_ANGLE, 10.0F * 0.0174532925F, 620U, 200U, 45U},
//     {CHASSIS_ACTION_FRONT_ANGLE, 93.0F * 0.0174532925F, 750U, 750U, 50U},
//     {CHASSIS_ACTION_REAR_ANGLE, 25.0F * 0.0174532925F, 1250U, 100U, 50U},
// };

// 慢速
static const ChassisActionCommand_t g_chassis_step_up_action[] = {
    {CHASSIS_ACTION_FRONT_ANGLE, 8.0F * 0.0174532925F, 0U, 400U, 100U},
    {CHASSIS_ACTION_WHEEL_SPEED, 0.8F, 100U, 2000U, 0U},
    {CHASSIS_ACTION_TRACK_SPEED, 0.8F, 100U, 2000U, 0U},
    {CHASSIS_ACTION_REAR_ANGLE, 100.0F * 0.0174532925F, 270U, 370U, 10U},
    {CHASSIS_ACTION_REAR_ANGLE, 15.0F * 0.0174532925F, 750U, 300U, 10U},
    {CHASSIS_ACTION_FRONT_ANGLE, 93.0F * 0.0174532925F, 800U, 750U, 50U},
    {CHASSIS_ACTION_REAR_ANGLE, 25.0F * 0.0174532925F, 1250U, 150U, 50U},
};
#endif

/** @brief 本周期共享的遥控快照；行走和腿控使用同一帧字段。 */
typedef struct
{
    int16_t channel[4];
    int16_t dial;
    uint8_t sw1;
    bool ready;
} ChassisRemoteSnapshot_t;

static ChassisLegFeedback_t g_chassis_gantry_feedback[CHASSIS_GANTRY_AXIS_COUNT];
static uint32_t g_chassis_stepper_query_ms;


/* 公共限幅与遥控死区 */
static float chassis_clamp(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

static int16_t chassis_apply_remote_deadzone(int16_t channel)
{
    if ((channel > -(int16_t)RC_CH_DEADZONE) &&
        (channel < (int16_t)RC_CH_DEADZONE))
    {
        return 0;
    }
    return channel;
}

/* M3508 输出、反馈、麦轮解算与独立速度 PID */
/** @brief 停止输出时清除六台速度 PID 的运行状态。 */
static void chassis_reset_pid(void)
{
    uint8_t wheel;

    for (wheel = 0U; wheel < (uint8_t)CHASSIS_WHEEL_COUNT; ++wheel)
    {
        (void)pid_reset(&g_chassis.wheel_speed_pid[wheel]);
    }
    for (wheel = 0U; wheel < (uint8_t)CHASSIS_TRACK_COUNT; ++wheel)
    {
        (void)pid_reset(&g_chassis.track_speed_pid[wheel]);
    }
}

/** @brief 清除两路 DJI 组帧的全部电流及目标，防止未选中槽位沿用旧输出。 */
static void chassis_set_zero_current(void)
{
    uint8_t wheel;

    for (wheel = 0U; wheel < (uint8_t)CHASSIS_WHEEL_COUNT; ++wheel)
    {
        g_chassis.wheel_motor[wheel].Data.SET_Current = 0;
        g_chassis.wheel_speed_reference_rpm[wheel] = 0.0F;
    }
    for (wheel = 0U; wheel < (uint8_t)CHASSIS_TRACK_COUNT; ++wheel)
    {
        g_chassis.track_motor[wheel].Data.SET_Current = 0;
        g_chassis.track_speed_reference_rpm[wheel] = 0.0F;
    }
}

/** @brief 清零四麦轮输出；动作连续运行时保留 PID 状态，其余情况复位 PID。 */
static void chassis_stop_wheels(void)
{
    uint8_t wheel;

#if CHASSIS_LEG_CONTROL_ENABLED
    /* 旧总流程每周期调用停止入口；正在执行的动作闭环保留上一周期 PID 状态。 */
    const bool keep_pid = (g_chassis_leg_transition.active
#if CHASSIS_GANTRY_CONTROL_ENABLED
        || g_chassis_gantry_transition.active
#endif
        ) && g_chassis_action.wheel_pid_active;
    g_chassis_action.wheel_pid_active = false;
#else
    const bool keep_pid = false;
#endif
    for (wheel = 0U; wheel < (uint8_t)CHASSIS_WHEEL_COUNT; ++wheel)
    {
        if (!keep_pid)
        {
            (void)pid_reset(&g_chassis.wheel_speed_pid[wheel]);
        }
        g_chassis.wheel_motor[wheel].Data.SET_Current = 0;
        g_chassis.wheel_speed_reference_rpm[wheel] = 0.0F;
    }
}

/** @brief 清零两台履带输出；动作连续运行时保留 PID 状态，其余情况复位 PID。 */
static void chassis_stop_tracks(void)
{
    uint8_t track;

#if CHASSIS_LEG_CONTROL_ENABLED
    /* 旧总流程每周期调用停止入口；正在执行的动作闭环保留上一周期 PID 状态。 */
    const bool keep_pid = (g_chassis_leg_transition.active
#if CHASSIS_GANTRY_CONTROL_ENABLED
        || g_chassis_gantry_transition.active
#endif
        ) && g_chassis_action.track_pid_active;
    g_chassis_action.track_pid_active = false;
#else
    const bool keep_pid = false;
#endif
    for (track = 0U; track < (uint8_t)CHASSIS_TRACK_COUNT; ++track)
    {
        if (!keep_pid)
        {
            (void)pid_reset(&g_chassis.track_speed_pid[track]);
        }
        g_chassis.track_motor[track].Data.SET_Current = 0;
        g_chassis.track_speed_reference_rpm[track] = 0.0F;
    }
}

static void chassis_stop_gantry(void)
{
    g_chassis.gantry_enabled = false;
    const bool x_sent = Stepper_Motor_Set_Cmd(&g_chassis.gantry_x_motor, Stepper_Disable) == HAL_OK;
    const bool z_sent = DM_Disable_Motor(&hfdcan2, 0x05U, Mit_mode, 0U) == 0U;
    if (!x_sent || !z_sent)
    {
        g_chassis.gantry_fault = true;
    }
#if CHASSIS_LEG_CONTROL_ENABLED && CHASSIS_GANTRY_CONTROL_ENABLED
    g_chassis_gantry_x_speed_mode = false;
    g_chassis_gantry_transition.active = false;
    g_chassis_gantry_action.commands = NULL;
    g_chassis.gantry_transition_status = CHASSIS_LEG_TRANSITION_FAILED;
#endif
}

/**
 * @brief 按 C620 大端格式写入一个电机电流槽位。
 * @note slot 0~3 分别对应当前命令帧覆盖的连续四个电机 ID。
 */
static void chassis_pack_current(uint8_t data[8],
    uint8_t slot,
    int16_t current)
{
    const uint16_t command = (uint16_t)current;
    const uint8_t offset = (uint8_t)(slot * 2U);

    data[offset] = (uint8_t)(command >> 8U);
    data[offset + 1U] = (uint8_t)command;
}

/** @brief 唯一的 DJI 组发送入口；两路即使一路失败也都尝试发送。 */
static bool chassis_send_current(void)
{
    uint8_t group_201_to_204[8] = {0U};
    uint8_t track_group[8] = {0U};
    bool wheel_sent;
    bool track_sent;

    /*
     * 0x200: slot0=右前(0x201)，slot1=左前，slot2=左后，slot3=右后。
     * 本函数是四个底盘 DJI 电机分组帧的唯一发送者。
     */
    chassis_pack_current(
        group_201_to_204,
        0U,
        g_chassis.wheel_motor[CHASSIS_WHEEL_RIGHT_FRONT].Data.SET_Current);
    chassis_pack_current(
        group_201_to_204,
        1U,
        g_chassis.wheel_motor[CHASSIS_WHEEL_LEFT_FRONT].Data.SET_Current);
    chassis_pack_current(
        group_201_to_204,
        2U,
        g_chassis.wheel_motor[CHASSIS_WHEEL_LEFT_BACK].Data.SET_Current);
    chassis_pack_current(
        group_201_to_204,
        3U,
        g_chassis.wheel_motor[CHASSIS_WHEEL_RIGHT_BACK].Data.SET_Current);
    chassis_pack_current(track_group, 0U,
        g_chassis.track_motor[CHASSIS_TRACK_LEFT].Data.SET_Current);
    chassis_pack_current(track_group, 1U,
        g_chassis.track_motor[CHASSIS_TRACK_RIGHT].Data.SET_Current);
    wheel_sent = canx_send_data(&hfdcan1, Chassis_3508_MotorA_TxID,
                     group_201_to_204, 8U) == 0U;
    track_sent = canx_send_data(&hfdcan3, Chassis_3508_MotorA_TxID,
                     track_group, 8U) == 0U;
    return wheel_sent && track_sent;
}

/** @brief 调用者持有临界区；now_ms 与当前反馈属于同一次原子采样。 */
static bool chassis_copy_m3508_feedback_locked(
    const DJI_Motor_Info_t motor[], int16_t speed_rpm[],
    uint8_t motor_count, uint32_t now_ms)
{
    bool feedback_ready = true;
    uint8_t motor_index;

    for (motor_index = 0U; motor_index < motor_count; ++motor_index)
    {
        speed_rpm[motor_index] = motor[motor_index].Data.Velocity;
        if (!motor[motor_index].feedback_valid ||
            ((uint32_t)(now_ms - motor[motor_index].last_feedback_time_ms) >
                CHASSIS_MOTOR_FEEDBACK_TIMEOUT_MS))
        {
            feedback_ready = false;
        }
    }
    return feedback_ready;
}

/** @brief 读取一组 M3508 速度和时间戳；所有电机反馈均须在 50 ms 内有效。 */
static bool chassis_read_m3508_feedback(const DJI_Motor_Info_t motor[],
    int16_t speed_rpm[],
    uint8_t motor_count)
{
    uint32_t now_ms;
    bool feedback_ready;

    if ((motor == NULL) || (speed_rpm == NULL) || (motor_count == 0U) ||
        (motor_count > (uint8_t)CHASSIS_WHEEL_COUNT))
    {
        return false;
    }

    taskENTER_CRITICAL();
    now_ms = DWT_GetTimeMs();
    feedback_ready = chassis_copy_m3508_feedback_locked(
        motor, speed_rpm, motor_count, now_ms);
    taskEXIT_CRITICAL();
    return feedback_ready;
}

/** @brief Engineer 麦轮数组顺序 RF/LF/LB/RB 的目标转速解算。 */
static void chassis_mecanum_calculate(float vx_m_s,
    float vy_m_s,
    float wz_rad_s)
{
    const float rotation_lever_m =
        (CHASSIS_WHEELBASE_M + CHASSIS_TRACK_WIDTH_M) * 0.5F;
    const float motor_rpm_per_m_s =
        60.0F * CHASSIS_M3508_REDUCTION_RATIO /
        CHASSIS_WHEEL_CIRCUMFERENCE_M;
    float max_wheel_rpm = 0.0F;
    float scale;
    uint8_t wheel;

    g_chassis.wheel_speed_reference_rpm[CHASSIS_WHEEL_RIGHT_FRONT] =
        (vx_m_s - vy_m_s + wz_rad_s * rotation_lever_m) *
        motor_rpm_per_m_s;
    g_chassis.wheel_speed_reference_rpm[CHASSIS_WHEEL_LEFT_FRONT] =
        (-vx_m_s - vy_m_s + wz_rad_s * rotation_lever_m) *
        motor_rpm_per_m_s;
    g_chassis.wheel_speed_reference_rpm[CHASSIS_WHEEL_LEFT_BACK] =
        (vx_m_s - vy_m_s - wz_rad_s * rotation_lever_m) *
        motor_rpm_per_m_s;
    g_chassis.wheel_speed_reference_rpm[CHASSIS_WHEEL_RIGHT_BACK] =
        (-vx_m_s - vy_m_s - wz_rad_s * rotation_lever_m) *
        motor_rpm_per_m_s;

    for (wheel = 0U; wheel < (uint8_t)CHASSIS_WHEEL_COUNT; ++wheel)
    {
        const float wheel_rpm =
            fabsf(g_chassis.wheel_speed_reference_rpm[wheel]);
        if (wheel_rpm > max_wheel_rpm)
        {
            max_wheel_rpm = wheel_rpm;
        }
    }

    if (max_wheel_rpm > (float)MAX_3508_RPM)
    {
        scale = (float)MAX_3508_RPM / max_wheel_rpm;
        for (wheel = 0U; wheel < (uint8_t)CHASSIS_WHEEL_COUNT; ++wheel)
        {
            g_chassis.wheel_speed_reference_rpm[wheel] *= scale;
        }
    }
}

/** @brief 履带线速度换算为左右电机RPM，手动和自动动作共用。 */
static void chassis_track_speed_to_rpm(float speed_m_s, float reference_rpm[CHASSIS_TRACK_COUNT])
{
    const float rpm = chassis_clamp(
        speed_m_s * 60.0F * CHASSIS_M3508_REDUCTION_RATIO /
            (2.0F * 3.14159265F * CHASSIS_TRACK_DRIVE_RADIUS_M),
        -(float)MAX_3508_RPM, (float)MAX_3508_RPM);
    reference_rpm[CHASSIS_TRACK_LEFT] = rpm;
    reference_rpm[CHASSIS_TRACK_RIGHT] = -rpm;
}

/** @brief 麦轮/履带共用速度环计算，各台电机保留独立PID状态。 */
static bool chassis_update_speed_control(bool tracks, const int16_t speed_rpm[])
{
    const uint8_t count = tracks ? (uint8_t)CHASSIS_TRACK_COUNT : (uint8_t)CHASSIS_WHEEL_COUNT;
    DJI_Motor_Info_t *motor = tracks ? g_chassis.track_motor : g_chassis.wheel_motor;
    PidController_t *pid = tracks ? g_chassis.track_speed_pid : g_chassis.wheel_speed_pid;
    const float *reference = tracks ? g_chassis.track_speed_reference_rpm : g_chassis.wheel_speed_reference_rpm;
    uint8_t index;

    if (speed_rpm == NULL)
    {
        return false;
    }
    for (index = 0U; index < count; ++index)
    {
        float current_command;
        if (pid_compute(&pid[index], reference[index], (float)speed_rpm[index],
                CHASSIS_TASK_PERIOD_S,
                &current_command) != PID_STATUS_OK)
        {
            return false;
        }

        motor[index].Data.SET_Current = (int16_t)current_command;
    }
    return true;
}

/** @brief 调用者持有临界区；四腿和Z轴共用DM反馈读取。 */
static ChassisLegFeedback_t chassis_copy_dm_feedback_locked(
    const DM_Motor_Info_t *motor, uint32_t now_ms)
{
    ChassisLegFeedback_t feedback;

    feedback.position_rad = motor->Data.pos;
    feedback.velocity_rad_s = motor->Data.vel;
    feedback.torque_nm = motor->Data.tor;
    feedback.state = motor->Data.state;
    feedback.sequence = motor->feedback_sequence;
    feedback.fresh = motor->feedback_valid &&
        ((uint32_t)(now_ms - motor->last_feedback_time_ms) <=
            CHASSIS_MOTOR_FEEDBACK_TIMEOUT_MS);
    feedback.valid = false;
    return feedback;
}

/** @brief 步进完整系统回复与DM反馈共用时间戳、序号和时效判断。 */
static void chassis_read_gantry_feedback(void)
{
    const Stepper_Motor_Info_t *motor = &g_chassis.gantry_x_motor;
    ChassisLegFeedback_t *x = &g_chassis_gantry_feedback[CHASSIS_GANTRY_X];
    ChassisLegFeedback_t *z = &g_chassis_gantry_feedback[CHASSIS_GANTRY_Z];

    taskENTER_CRITICAL();
    const uint32_t now_ms = DWT_GetTimeMs();
    x->position_rad = motor->Data.total_position;
    x->velocity_rad_s = motor->Data.speed;
    x->state = (motor->Data.motor_status & 0x08U) ?
        DM_MOTOR_STATE_OVERLOAD : ((motor->Data.motor_status & 0x01U) ?
            DM_MOTOR_STATE_ENABLED : DM_MOTOR_STATE_DISABLED);
    x->sequence = motor->feedback_sequence;
    x->fresh = motor->feedback_valid &&
        ((uint32_t)(now_ms - motor->last_feedback_time_ms) <= CHASSIS_MOTOR_FEEDBACK_TIMEOUT_MS);
    *z = chassis_copy_dm_feedback_locked(&g_chassis.gantry_z_motor, now_ms);
    taskEXIT_CRITICAL();
    for (uint32_t axis = 0U; axis < CHASSIS_GANTRY_AXIS_COUNT; ++axis)
    {
        ChassisLegFeedback_t *feedback = &g_chassis_gantry_feedback[axis];
        feedback->fresh = feedback->fresh && isfinite(feedback->position_rad) &&
            isfinite(feedback->velocity_rad_s);
        feedback->valid = feedback->fresh;
        g_chassis.gantry_feedback_ready[axis] = feedback->valid;
    }
}

#if CHASSIS_LEG_CONTROL_ENABLED
/* DM4340 反馈、力矩 PD 与角度换算 */
/** @brief 四腿共用一次取时，在同一临界区复制本周期反馈。 */
static void chassis_read_leg_feedback_batch(
    ChassisLegFeedback_t feedback[CHASSIS_LEG_COUNT])
{
    uint32_t now_ms;
    uint32_t leg;

    taskENTER_CRITICAL();
    /* 在锁内重新取时，避免 CAN 更新后的新时间戳被误判为离线。 */
    now_ms = DWT_GetTimeMs();
    for (leg = 0U; leg < (uint32_t)CHASSIS_LEG_COUNT; ++leg)
    {
        feedback[leg] = chassis_copy_dm_feedback_locked(&g_chassis.leg_motor[leg], now_ms);
    }
    taskEXIT_CRITICAL();

    for (leg = 0U; leg < (uint32_t)CHASSIS_LEG_COUNT; ++leg)
    {
        feedback[leg].valid = feedback[leg].fresh &&
            isfinite(feedback[leg].position_rad) &&
            isfinite(feedback[leg].velocity_rad_s);
    }
}

/** @brief 使用同一份反馈确认使能/失能；超时由各流程判断。 */
static bool chassis_leg_state_confirmed(uint32_t leg,
    const ChassisLegFeedback_t *feedback,
    DM_Motor_State_e expected_state)
{
    const bool enabled = (expected_state == DM_MOTOR_STATE_ENABLED);

    return (leg < (uint32_t)CHASSIS_LEG_COUNT) && (feedback != NULL) &&
        feedback->fresh && (feedback->state == expected_state) &&
        (((enabled ? g_chassis_leg_management.enable_sent_mask : g_chassis_leg_management.disable_sent_mask) & (1U << leg)) != 0U) &&
        (feedback->sequence != (enabled ? g_chassis_leg_management.enable_sequence[leg] : g_chassis_leg_management.disable_sequence[leg]));
}

/**
 * @brief 将 H7 外部 PD 计算出的力矩作为 MIT 力矩字段发送给一台 J4340。
 * @note MIT 的位置、速度、kp、kd 字段为零；协议层负责力矩范围限幅。
 */
static bool chassis_send_leg_torque(uint32_t leg, float torque_nm)
{
    DM_Motor_MitCommand_t applied;

    if ((leg >= (uint32_t)CHASSIS_LEG_COUNT) ||
        !isfinite(torque_nm))
    {
        return false;
    }

    if (DM_Motor_Ctrl(&hfdcan2,
        &g_chassis.leg_motor[leg],
        0.0F,
        0.0F,
        0.0F,
        0.0F,
        torque_nm,
        0U,
        &applied) != 0U)
    {
        return false;
    }
    g_chassis.leg_submitted_torque_nm[leg] = applied.torq;
    return true;
}

/** @brief 四腿和Z轴共用的H7外部位置、速度PD。 */
static bool chassis_leg_pd_tracking_torque(
    const ChassisLegPdParam_t *pd,
    const ChassisLegFeedback_t *feedback,
    float target_position_rad,
    float target_velocity_rad_s,
    float *torque_command)
{
    float kp;
    float kd;

    if ((pd == NULL) ||
        (feedback == NULL) || (torque_command == NULL) ||
        !isfinite(target_position_rad) ||
        !isfinite(target_velocity_rad_s))
    {
        return false;
    }

    kp = pd->kp;
    kd = pd->kd;
    if (!isfinite(kp) || !isfinite(kd) || (kp < 0.0F) || (kd < 0.0F))
    {
        return false;
    }

    *torque_command =
        kp * (target_position_rad - feedback->position_rad) -
        kd * (feedback->velocity_rad_s - target_velocity_rad_s);
    return isfinite(*torque_command);
}

/** @brief 前后腿各自的可活动上限；所有角度限幅和归零搜索共用。 */
static float chassis_leg_max_angle_rad(uint32_t leg)
{
    const bool front_leg = (leg == (uint32_t)CHASSIS_LEG_RIGHT_FRONT) ||
        (leg == (uint32_t)CHASSIS_LEG_LEFT_FRONT);

    return front_leg ? CHASSIS_LEG_FRONT_MAX_ANGLE_RAD : CHASSIS_LEG_REAR_MAX_ANGLE_RAD;
}

/** @brief 把相对机械零位的腿角转换为对应电机的绝对位置。 */
static float chassis_leg_position_from_homed_angle(uint32_t leg,
    float angle_rad)
{
    const float limited_angle = chassis_clamp(angle_rad,
        0.0F,
        chassis_leg_max_angle_rad(leg));

    return (((leg == (uint32_t)CHASSIS_LEG_RIGHT_FRONT) ||
                (leg == (uint32_t)CHASSIS_LEG_RIGHT_BACK))
                   ? 1.0F
                   : -1.0F) *
        limited_angle;
}

/** @brief 按前/后腿可活动范围限制相对零位的角度，再换算为电机绝对位置。 */
static float chassis_leg_clamp_homed_target(uint32_t leg, float target_rad)
{
    return chassis_leg_position_from_homed_angle(
        leg, (((leg == (uint32_t)CHASSIS_LEG_RIGHT_FRONT) || (leg == (uint32_t)CHASSIS_LEG_RIGHT_BACK)) ? 1.0F : -1.0F) * target_rad);
}

/** @brief 清除腿使能/失能记录，供归零、姿态切换和故障停止共用。 */
static void chassis_reset_leg_management_tracking(void)
{
    g_chassis_leg_management.enable_sent_mask = 0U;
    g_chassis_leg_management.disable_sent_mask = 0U;
    g_chassis_leg_management.target_initialized_mask = 0U;
    g_chassis_leg_management.management_started = false;
}

/**
 * @brief 非阻塞管理腿使能/失能，每 20 ms 请求一次，运动帧随底盘任务周期。
 * @note 不在使能范围内的腿请求失能；需使能的腿先成功发送零力矩，再发送使能。
 *       收到本次请求之后的新反馈才能确认状态，不以发送成功代替电机确认。
 * @return 发送失败的电机位掩码；0 表示本周期没有发送失败。
 */
static uint8_t chassis_manage_legs(uint32_t now_ms, uint8_t active_mask)
{
    uint32_t leg;
    uint8_t failed_mask = 0U;

    if (g_chassis_leg_management.management_started &&
        ((uint32_t)(now_ms - g_chassis_leg_management.management_time_ms) <
            CHASSIS_LEG_MANAGEMENT_PERIOD_MS))
    {
        return 0U;
    }
    g_chassis_leg_management.management_started = true;
    g_chassis_leg_management.management_time_ms = now_ms;
    for (leg = 0U; leg < (uint32_t)CHASSIS_LEG_COUNT; ++leg)
    {
        DM_Motor_Info_t *motor = &g_chassis.leg_motor[leg];
        const uint8_t leg_bit = (uint8_t)(1U << leg);
        const bool active = (active_mask & leg_bit) != 0U;
        uint32_t sequence;

        taskENTER_CRITICAL();
        sequence = motor->feedback_sequence;
        taskEXIT_CRITICAL();
        if (active)
        {
            g_chassis_leg_management.disable_sent_mask &= (uint8_t)~leg_bit;
            if ((g_chassis_leg_management.target_initialized_mask & leg_bit) != 0U)
            {
                continue;
            }
            if (!chassis_send_leg_torque(leg, 0.0F) ||
                (DM_Enable_Motor(&hfdcan2,
                     (uint16_t)motor->ID_Set.TxIdentifier,
                     (uint16_t)Mit_mode, 0U) != 0U))
            {
                failed_mask |= leg_bit;
                continue;
            }
            if ((g_chassis_leg_management.enable_sent_mask & leg_bit) == 0U)
            {
                g_chassis_leg_management.enable_sequence[leg] = sequence;
                g_chassis_leg_management.enable_sent_mask |= leg_bit;
            }
        }
        else
        {
            if (DM_Disable_Motor(&hfdcan2,
                    (uint16_t)motor->ID_Set.TxIdentifier,
                    (uint16_t)Mit_mode, 0U) != 0U)
            {
                failed_mask |= leg_bit;
                continue;
            }
            if ((g_chassis_leg_management.disable_sent_mask & leg_bit) == 0U)
            {
                g_chassis_leg_management.disable_sequence[leg] = sequence;
                g_chassis_leg_management.disable_sent_mask |= leg_bit;
            }
            g_chassis_leg_management.target_initialized_mask &= (uint8_t)~leg_bit;
            g_chassis_leg_management.enable_sent_mask &= (uint8_t)~leg_bit;
        }
    }
    return failed_mask;
}

#if CHASSIS_GANTRY_CONTROL_ENABLED
static bool chassis_gantry_set_enabled(uint32_t axis, bool enabled)
{
    if (axis == CHASSIS_GANTRY_X)
    {
        return Stepper_Motor_Set_Cmd(&g_chassis.gantry_x_motor,
            enabled ? Stepper_Enable : Stepper_Disable) == HAL_OK;
    }
    return (enabled ? DM_Enable_Motor(&hfdcan2, 0x05U, Mit_mode, 0U) :
        DM_Disable_Motor(&hfdcan2, 0x05U, Mit_mode, 0U)) == 0U;
}

static bool chassis_gantry_send_torque(float torque)
{
    return DM_Motor_Ctrl(&hfdcan2, &g_chassis.gantry_z_motor,
        0.0F, 0.0F, 0.0F, 0.0F, torque, 0U, NULL) == 0U;
}

static void chassis_prepare_gantry(uint32_t now_ms, bool enabled)
{
    g_chassis.gantry_enabled = enabled;
    g_chassis_gantry_x_speed_mode = false;
    g_chassis_gantry_enable_sent = 0U;
    g_chassis_gantry_target_initialized = 0U;
    g_chassis_gantry_start_ms = now_ms;
    /* 首次管理延后一个周期，错开四腿的使能帧，不依赖四腿反馈。 */
    g_chassis_gantry_management_ms = now_ms;
    g_chassis_gantry_position_ms = now_ms - CHASSIS_STEPPER_PERIOD_MS;
}

static uint8_t chassis_manage_gantry(uint32_t now_ms, uint8_t active_mask)
{
    if ((uint32_t)(now_ms - g_chassis_gantry_management_ms) < CHASSIS_LEG_MANAGEMENT_PERIOD_MS)
    {
        return 0U;
    }
    g_chassis_gantry_management_ms = now_ms;
    uint8_t failed_mask = 0U;
    for (uint32_t axis = 0U; axis < CHASSIS_GANTRY_AXIS_COUNT; ++axis)
    {
        const uint8_t bit = (uint8_t)(1U << axis);
        const ChassisLegFeedback_t *feedback = &g_chassis_gantry_feedback[axis];
        if ((active_mask & bit) == 0U)
        {
            g_chassis_gantry_enable_sent &= (uint8_t)~bit;
            g_chassis_gantry_target_initialized &= (uint8_t)~bit;
            if ((!feedback->fresh || (feedback->state != DM_MOTOR_STATE_DISABLED)) &&
                !chassis_gantry_set_enabled(axis, false))
            {
                failed_mask |= bit;
            }
        }
        else if ((g_chassis_gantry_target_initialized & bit) == 0U)
        {
            if (((g_chassis_gantry_enable_sent & bit) != 0U) &&
                feedback->fresh && (feedback->state == DM_MOTOR_STATE_ENABLED) &&
                (feedback->sequence != g_chassis_gantry_enable_sequence[axis]))
            {
                g_chassis.gantry_target_position_rad[axis] = feedback->position_rad;
                g_chassis.gantry_target_velocity_rad_s[axis] = 0.0F;
                g_chassis_gantry_target_initialized |= bit;
                continue;
            }
            const bool zero_sent = (axis == CHASSIS_GANTRY_X) ?
                (Stepper_Motor_Set_Speed(&g_chassis.gantry_x_motor, 0, 0U) == HAL_OK) :
                chassis_gantry_send_torque(0.0F);
            if (!zero_sent || !chassis_gantry_set_enabled(axis, true))
            {
                failed_mask |= bit;
                continue;
            }
            if ((g_chassis_gantry_enable_sent & bit) == 0U)
            {
                g_chassis_gantry_enable_sequence[axis] = feedback->sequence;
                g_chassis_gantry_enable_sent |= bit;
            }
        }
    }
    return failed_mask;
}

#endif

// 原四腿目标控制和保持入口，按要求注释保留，供回退。
// /** @brief 使用调用者提供的四腿反馈跟踪位置目标；保持时目标速度传 NULL。 */
// static bool chassis_control_leg_targets(
//     const ChassisLegFeedback_t feedback_snapshot[CHASSIS_LEG_COUNT],
//     const float velocity_reference[CHASSIS_LEG_COUNT])
// {
//     uint32_t leg;
//
//     for (leg = 0U; leg < (uint32_t)CHASSIS_LEG_COUNT; ++leg)
//     {
//         const ChassisLegFeedback_t *feedback = &feedback_snapshot[leg];
//         float torque_command;
//
//         if (!feedback->valid || (feedback->state != DM_MOTOR_STATE_ENABLED))
//         {
//             return false;
//         }
//         if (!chassis_leg_pd_tracking_torque(&g_chassis.leg_pd[leg],
//                 feedback,
//                 g_chassis_leg_home[leg].target_position_rad,
//                 (velocity_reference != NULL) ? velocity_reference[leg] : 0.0F,
//                 &torque_command) ||
//             !chassis_send_leg_torque(leg, torque_command))
//         {
//             return false;
//         }
//     }
//     return true;
// }
//
// /** @brief 保留原来的无参数保持入口，动作所需的反馈/速度参数由新增函数适配。 */
// static bool chassis_hold_homed_legs(void)
// {
//     ChassisLegFeedback_t feedback[CHASSIS_LEG_COUNT];
//
//     chassis_read_leg_feedback_batch(feedback);
//     return chassis_control_leg_targets(feedback, NULL);
// }

/** @brief 离开麦轮控制、归零或腿故障时清理悬挂标定和渐变进度。 */
static void chassis_reset_leg_suspension(void)
{
    g_chassis.leg_suspension_state = (ChassisLegSuspensionState_t){0};
}

/** @brief 在原 PD 力矩上渐变接入承重补偿、柔顺控制和慢速角度修正。 */
static bool chassis_update_leg_suspension(
    const ChassisLegFeedback_t feedback[CHASSIS_LEG_COUNT],
    float torque_nm[CHASSIS_LEG_COUNT])
{
    const TickType_t now = xTaskGetTickCount();
    const TickType_t elapsed = now - g_chassis.leg_suspension_state.last_tick;
    const float dt =
        (g_chassis.leg_suspension_state.last_tick != 0U &&
         elapsed <= pdMS_TO_TICKS(20U)) ?
        (float)elapsed / (float)configTICK_RATE_HZ : 0.0F;
    float target_speed[CHASSIS_LEG_COUNT];
    bool stable = dt > 0.0F;

    g_chassis.leg_suspension_state.last_tick = now;

    for (uint32_t leg = 0U; leg < CHASSIS_LEG_COUNT; ++leg)
    {
        const ChassisLegSuspensionParam_t *p =
            &g_chassis.leg_suspension[leg];
        const float target =
            g_chassis_leg_home[leg].target_position_rad;
        const float change =
            target - g_chassis.leg_suspension_state.previous_target[leg];

        if (!isfinite(p->pd.kp) || p->pd.kp < 0.0F ||
            !isfinite(p->pd.kd) || p->pd.kd < 0.0F ||
            !isfinite(p->ki) || p->ki < 0.0F ||
            !isfinite(p->soft_angle_rad) || p->soft_angle_rad < 0.0F ||
            !isfinite(p->edge_kp) || p->edge_kp < 0.0F ||
            !isfinite(p->max_torque_nm) || p->max_torque_nm <= 0.0F)
        {
            chassis_reset_leg_suspension();
            return true; /* 参数未配置时，沿用原 PD。 */
        }

        target_speed[leg] = dt > 0.0F ? change / dt : 0.0F;
        g_chassis.leg_suspension_state.previous_target[leg] = target;

        if (fabsf(change) > 0.000001F ||
            fabsf(feedback[leg].velocity_rad_s) > 0.0174532925F ||
            (!g_chassis.leg_suspension_state.ready &&
             fabsf(torque_nm[leg]) >= p->max_torque_nm))
        {
            stable = false;
        }
    }

    g_chassis.leg_suspension_state.stable_s = stable ?
        fminf(g_chassis.leg_suspension_state.stable_s + dt, 1.0F) : 0.0F;

    if (!g_chassis.leg_suspension_state.ready)
    {
        for (uint32_t leg = 0U; leg < CHASSIS_LEG_COUNT; ++leg)
        {
            if (stable)
            {
                g_chassis.leg_suspension_state.support_nm[leg] +=
                    g_chassis.leg_submitted_torque_nm[leg] * dt;
            }
            else
            {
                g_chassis.leg_suspension_state.support_nm[leg] = 0.0F;
            }
        }
        if (g_chassis.leg_suspension_state.stable_s < 0.3F)
        {
            return true;
        }
        for (uint32_t leg = 0U; leg < CHASSIS_LEG_COUNT; ++leg)
        {
            g_chassis.leg_suspension_state.support_nm[leg] /=
                g_chassis.leg_suspension_state.stable_s;
        }
        g_chassis.leg_suspension_state.ready = true;
    }

    g_chassis.leg_suspension_state.blend =
        fminf(g_chassis.leg_suspension_state.blend + dt / 0.3F, 1.0F);

    for (uint32_t leg = 0U; leg < CHASSIS_LEG_COUNT; ++leg)
    {
        const ChassisLegSuspensionParam_t *p =
            &g_chassis.leg_suspension[leg];
        const float target =
            g_chassis_leg_home[leg].target_position_rad;
        const float error = target - feedback[leg].position_rad;
        float spring;
        float output;

        if (!chassis_leg_pd_tracking_torque(
                &p->pd, &feedback[leg], target,
                target_speed[leg], &spring))
        {
            return false;
        }

        /* 靠近原活动边界时，缩小柔顺工作区；目标角度保持由原流程更新。 */
        const float soft_angle = fminf(
            p->soft_angle_rad,
            fmaxf(0.0F, fminf(fabsf(target),
                chassis_leg_max_angle_rad(leg) - fabsf(target))));
        const float excess = fabsf(error) - soft_angle;

        if (excess > 0.0F)
        {
            spring += copysignf(p->edge_kp * excess, error);
        }

        output = g_chassis.leg_suspension_state.support_nm[leg] + spring;

        /* 稳定后慢修正；冲击、目标变化和饱和期间暂停。 */
        if (g_chassis.leg_suspension_state.blend >= 1.0F &&
            g_chassis.leg_suspension_state.stable_s >= 0.05F &&
            fabsf(output) < p->max_torque_nm)
        {
            g_chassis.leg_suspension_state.support_nm[leg] = chassis_clamp(
                g_chassis.leg_suspension_state.support_nm[leg] +
                    p->ki * error * dt,
                -p->max_torque_nm, p->max_torque_nm);
            output = g_chassis.leg_suspension_state.support_nm[leg] + spring;
        }

        if (!isfinite(output))
        {
            return false;
        }
        output = chassis_clamp(
            output, -p->max_torque_nm, p->max_torque_nm);
        torque_nm[leg] += g_chassis.leg_suspension_state.blend *
            (output - torque_nm[leg]);
    }
    return true;
}

/** @brief 先计算四腿力矩，再按需接入悬挂并依次发送。 */
static bool chassis_control_leg_targets(
    const ChassisLegFeedback_t feedback_snapshot[CHASSIS_LEG_COUNT],
    const float velocity_reference[CHASSIS_LEG_COUNT],
    bool use_suspension)
{
    float torque_command[CHASSIS_LEG_COUNT];

    for (uint32_t leg = 0U; leg < CHASSIS_LEG_COUNT; ++leg)
    {
        const ChassisLegFeedback_t *feedback = &feedback_snapshot[leg];

        if (!feedback->valid || feedback->state != DM_MOTOR_STATE_ENABLED ||
            !chassis_leg_pd_tracking_torque(
                &g_chassis.leg_pd[leg], feedback,
                g_chassis_leg_home[leg].target_position_rad,
                velocity_reference != NULL ? velocity_reference[leg] : 0.0F,
                &torque_command[leg]))
        {
            return false;
        }
    }

    if (use_suspension &&
        !chassis_update_leg_suspension(feedback_snapshot, torque_command))
    {
        return false;
    }

    for (uint32_t leg = 0U; leg < CHASSIS_LEG_COUNT; ++leg)
    {
        if (!chassis_send_leg_torque(leg, torque_command[leg]))
        {
            return false;
        }
    }
    return true;
}

/** @brief 共享原反馈快照；仅麦轮控制阶段启用悬挂。 */
static bool chassis_hold_homed_legs(bool use_suspension)
{
    ChassisLegFeedback_t feedback[CHASSIS_LEG_COUNT];

    chassis_read_leg_feedback_batch(feedback);
    return chassis_control_leg_targets(feedback, NULL, use_suspension);
}

#if CHASSIS_GANTRY_CONTROL_ENABLED
/* X每20ms下发手动速度或自动位置；Z外部PD沿用底盘周期。 */
static bool chassis_control_gantry(uint32_t now_ms, float manual_speed)
{
    if (!g_chassis.gantry_enabled || g_chassis.gantry_fault)
    {
        return chassis_manage_gantry(now_ms, 0U) == 0U;
    }
    if (chassis_manage_gantry(now_ms, 0x03U) != 0U)
    {
        return false;
    }
    for (uint32_t axis = 0U; axis < CHASSIS_GANTRY_AXIS_COUNT; ++axis)
    {
        if ((g_chassis_gantry_target_initialized & (1U << axis)) == 0U)
        {
            if ((uint32_t)(now_ms - g_chassis_gantry_start_ms) > 500U)
            {
                return false;
            }
            continue;
        }
        const ChassisLegFeedback_t *feedback = &g_chassis_gantry_feedback[axis];
        if (!feedback->fresh || (feedback->state != DM_MOTOR_STATE_ENABLED))
        {
            return false;
        }
        if (axis == CHASSIS_GANTRY_X)
        {
            if (!g_chassis_gantry_transition.active && (manual_speed != 0.0F))
            {
                g_chassis_gantry_x_speed_mode = true;
            }
            if (g_chassis_gantry_x_speed_mode)
            {
                g_chassis.gantry_target_position_rad[axis] = feedback->position_rad;
                g_chassis.gantry_target_velocity_rad_s[axis] = manual_speed;
            }
            if ((uint32_t)(now_ms - g_chassis_gantry_position_ms) >= CHASSIS_STEPPER_PERIOD_MS)
            {
                g_chassis_gantry_position_ms = now_ms;
                const HAL_StatusTypeDef result = g_chassis_gantry_x_speed_mode ?
                    Stepper_Motor_Set_Speed(&g_chassis.gantry_x_motor, manual_speed, STEPPER_ACCEL) :
                    Stepper_Motor_Set_Position(&g_chassis.gantry_x_motor,
                        g_chassis.gantry_target_position_rad[axis],
                        STEPPER_MAX_SPEED_RAD_S, STEPPER_ACCEL);
                if (result != HAL_OK)
                {
                    return false;
                }
            }
        }
        else
        {
            float torque;
            if (!chassis_leg_pd_tracking_torque(&g_chassis.gantry_z_pd, feedback,
                    g_chassis.gantry_target_position_rad[axis],
                    g_chassis.gantry_target_velocity_rad_s[axis], &torque) ||
                !chassis_gantry_send_torque(torque))
            {
                return false;
            }
        }
    }
    return true;
}

#endif

/** @brief 仅清理腿组控制状态，立即尝试四腿零力矩及失能，不影响两组 M3508。 */
static void chassis_stop_legs(void)
{
    uint32_t leg;

    chassis_reset_leg_management_tracking();
    for (leg = 0U; leg < (uint32_t)CHASSIS_LEG_COUNT; ++leg)
    {
        (void)chassis_send_leg_torque(leg, 0.0F);
    }
    (void)chassis_manage_legs(DWT_GetTimeMs(), 0U);
}

/** @brief 只结束失败电机的归零，统一管理函数随后请求其失能。 */
static void chassis_fail_leg_homing(uint32_t leg)
{
    g_chassis_leg_home[leg].state = CHASSIS_LEG_HOME_FAILED;
    g_chassis.leg_homing_status[leg] = CHASSIS_LEG_HOMING_FAILED;
    (void)chassis_send_leg_torque(leg, 0.0F);
    g_chassis_leg_management.management_started = false;
}

/** @brief 腿组运行故障；保留零点，等待新的 MID->UP 恢复。 */
static void chassis_fail_legs(void)
{
    g_chassis.leg_fault = true;
    g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_FAILED;
    chassis_stop_legs();
}

/* 停止底盘三组；龙门架由独立流程处理明确下电。 */
static void chassis_stop_base(void)
{
    g_chassis_legs_disabled = true;
    g_chassis.leg_suspension_enabled = false;
    g_chassis_leg_transition.active = false;
    g_chassis_action = (ChassisAction_t){0};
    g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_FAILED;
    chassis_reset_leg_management_tracking();
    for (uint32_t leg = 0U; leg < CHASSIS_LEG_COUNT; ++leg)
    {
        (void)DM_Disable_Motor(&hfdcan2,
            (uint16_t)g_chassis.leg_motor[leg].ID_Set.TxIdentifier, Mit_mode, 0U);
    }
    chassis_stop_wheels();
    chassis_stop_tracks();
}

/* 四腿并行归零 */
/** @brief 寻位固定力矩的独立限速保护，不参与正常位置 PD。 */
static float chassis_leg_homing_torque(uint32_t leg,
    const ChassisLegFeedback_t *feedback)
{
    const bool front_leg = (leg == (uint32_t)CHASSIS_LEG_RIGHT_FRONT) ||
        (leg == (uint32_t)CHASSIS_LEG_LEFT_FRONT);
    const float torque = front_leg ? CHASSIS_LEG_FRONT_HOMING_TORQUE_NM : CHASSIS_LEG_REAR_HOMING_TORQUE_NM;
    const float directed_speed =
        (((leg == (uint32_t)CHASSIS_LEG_RIGHT_FRONT) ||
             (leg == (uint32_t)CHASSIS_LEG_RIGHT_BACK))
                ? -1.0F
                : 1.0F) *
        feedback->velocity_rad_s;
    /* 低于限速值的 80% 保持完整力矩，90% 时降至零，100% 时达到反向制动力矩。
     * 这是基于反馈的限速保护；实际速度峰值仍需实机核对。 */
    const float scale = chassis_clamp(
        (0.9F * CHASSIS_LEG_HOMING_SPEED_LIMIT_RAD_S - directed_speed) /
            (0.1F * CHASSIS_LEG_HOMING_SPEED_LIMIT_RAD_S),
        -1.0F, 1.0F);

    return (((leg == (uint32_t)CHASSIS_LEG_RIGHT_FRONT) ||
                (leg == (uint32_t)CHASSIS_LEG_RIGHT_BACK))
                   ? -1.0F
                   : 1.0F) *
        torque * scale;
}

/** @brief 接受请求后初始化一次，不改写上次结果。 */
static void chassis_start_leg_homing(uint32_t now_ms)
{
    uint32_t leg;

    g_chassis_legs_disabled = true;
    g_chassis_leg_homing_start_ms = now_ms;
    g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_RUNNING;
    chassis_reset_leg_management_tracking();
    g_chassis_leg_transition.active = false;

    for (leg = 0U; leg < (uint32_t)CHASSIS_LEG_COUNT; ++leg)
    {
        g_chassis_leg_home[leg] =
            (ChassisLegHome_t){.state = CHASSIS_LEG_HOME_WAIT_ENABLE};
    }
}

/** @brief 单台非阻塞寻位；自身稳定后立即保存，不等待其他电机。 */
static bool chassis_run_one_leg_homing(uint32_t leg,
    const ChassisLegFeedback_t *feedback, uint32_t now_ms)
{
    ChassisLegHome_t *home = &g_chassis_leg_home[leg];
    const uint32_t elapsed_ms = (uint32_t)(now_ms - g_chassis_leg_homing_start_ms);
    const uint8_t leg_bit = (uint8_t)(1U << leg);
    const bool waiting_enable = (home->state == CHASSIS_LEG_HOME_WAIT_ENABLE);
    float torque_command = 0.0F;

    if ((elapsed_ms > 8000U) || (waiting_enable && (elapsed_ms > 500U)))
    {
        return false;
    }
    if (!feedback->fresh && waiting_enable && !home->feedback_seen)
    {
        return true;
    }
    if (!feedback->valid || !isfinite(feedback->torque_nm))
    {
        return false;
    }
    home->feedback_seen = true;

    if (waiting_enable)
    {
        if ((feedback->state != DM_MOTOR_STATE_DISABLED) &&
            (feedback->state != DM_MOTOR_STATE_ENABLED))
        {
            return false;
        }
        if (!chassis_leg_state_confirmed(leg, feedback, DM_MOTOR_STATE_ENABLED))
        {
            return true;
        }

        home->start_position_rad = feedback->position_rad;
        home->feedback_sequence = feedback->sequence;
        home->state = CHASSIS_LEG_HOME_SEEKING;
        g_chassis_leg_management.target_initialized_mask |= leg_bit;
    }
    else if ((home->state < CHASSIS_LEG_HOME_WAIT_DISABLE) &&
        (feedback->state != DM_MOTOR_STATE_ENABLED))
    {
        return false;
    }

    switch (home->state)
    {
    case CHASSIS_LEG_HOME_SEEKING:
        torque_command = chassis_leg_homing_torque(leg, feedback);
        if (fabsf(feedback->position_rad - home->start_position_rad) >
            chassis_leg_max_angle_rad(leg))
        {
            return false;
        }
        if (feedback->sequence == home->feedback_sequence)
        {
            break;
        }
        home->feedback_sequence = feedback->sequence;
        if (fabsf(feedback->velocity_rad_s) >= (1.0F * 0.0174532925F))
        {
            home->verifying = false;
            break;
        }
        if (!home->verifying ||
            (fabsf(feedback->position_rad - home->verify_position_rad) >
                (1.0F * 0.0174532925F)))
        {
            home->verifying = true;
            home->verify_position_rad = feedback->position_rad;
            home->verify_start_ms = now_ms;
            break;
        }
        if ((uint32_t)(now_ms - home->verify_start_ms) >= 500U)
        {
            if (DM_Save_Motor_Zero(&hfdcan2,
                    (uint16_t)g_chassis.leg_motor[leg].ID_Set.TxIdentifier,
                    (uint16_t)Mit_mode, 0U) != 0U)
            {
                return false;
            }
            taskENTER_CRITICAL();
            home->feedback_sequence = g_chassis.leg_motor[leg].feedback_sequence;
            taskEXIT_CRITICAL();
            home->command_start_ms = now_ms;
            home->state = CHASSIS_LEG_HOME_WAIT_ZERO;
        }
        break;

    case CHASSIS_LEG_HOME_WAIT_ZERO:
        torque_command = chassis_leg_homing_torque(leg, feedback);
        if ((feedback->sequence != home->feedback_sequence) &&
            (fabsf(feedback->position_rad) <= (1.0F * 0.0174532925F)))
        {
            home->command_start_ms = now_ms;
            home->state = CHASSIS_LEG_HOME_WAIT_DISABLE;
            torque_command = 0.0F;
            g_chassis_leg_management.management_started = false;
        }
        else if ((uint32_t)(now_ms - home->command_start_ms) > 500U)
        {
            return false;
        }
        break;

    case CHASSIS_LEG_HOME_WAIT_DISABLE:
        if ((feedback->state != DM_MOTOR_STATE_ENABLED) &&
            (feedback->state != DM_MOTOR_STATE_DISABLED))
        {
            return false;
        }
        if (chassis_leg_state_confirmed(leg, feedback, DM_MOTOR_STATE_DISABLED))
        {
            home->state = CHASSIS_LEG_HOME_DONE;
            g_chassis.leg_homing_status[leg] = CHASSIS_LEG_HOMING_SUCCEEDED;
        }
        else if ((uint32_t)(now_ms - home->command_start_ms) > 500U)
        {
            return false;
        }
        break;

    default:
        return false;
    }

    return (home->state == CHASSIS_LEG_HOME_DONE) ||
        chassis_send_leg_torque(leg, torque_command);
}

/** @brief 逐台推进归零并返回仍需使能的电机掩码；已结束的电机不再寻位。 */
static uint8_t chassis_run_leg_homing(uint32_t now_ms)
{
    ChassisLegFeedback_t feedback[CHASSIS_LEG_COUNT];
    uint8_t active_mask = 0U;
    uint32_t leg;

    chassis_read_leg_feedback_batch(feedback);
    for (leg = 0U; leg < (uint32_t)CHASSIS_LEG_COUNT; ++leg)
    {
        if (g_chassis_leg_home[leg].state >= CHASSIS_LEG_HOME_DONE)
        {
            continue;
        }
        if (!chassis_run_one_leg_homing(leg, &feedback[leg], now_ms))
        {
            chassis_fail_leg_homing(leg);
        }
        if (g_chassis_leg_home[leg].state < CHASSIS_LEG_HOME_WAIT_DISABLE)
        {
            active_mask |= (uint8_t)(1U << leg);
        }
    }
    return active_mask;
}
#if CHASSIS_GANTRY_CONTROL_ENABLED
static void chassis_start_gantry_homing(uint32_t now_ms)
{
    chassis_prepare_gantry(now_ms, false);
    g_chassis_gantry_transition = (ChassisLegTransition_t){
        .active = true, .phase = CHASSIS_CONTROL_GANTRY_HOMING,
    };
    g_chassis.gantry_transition_status = CHASSIS_LEG_TRANSITION_RUNNING;
    for (uint32_t axis = 0U; axis < CHASSIS_GANTRY_AXIS_COUNT; ++axis)
    {
        g_chassis_gantry_home[axis] = (ChassisLegHome_t){
            .state = CHASSIS_LEG_HOME_WAIT_ENABLE,
        };
    }
    /* 参数留0时不启动寻位，不覆盖上次标定结果。 */
    if ((CHASSIS_GANTRY_X_HOMING_SPEED_RAD_S == 0) ||
        (CHASSIS_GANTRY_Z_HOMING_TORQUE_NM <= 0.0F))
    {
        for (uint32_t axis = 0U; axis < CHASSIS_GANTRY_AXIS_COUNT; ++axis)
        {
            g_chassis_gantry_home[axis].state = CHASSIS_LEG_HOME_FAILED;
        }
        g_chassis.gantry_transition_status = CHASSIS_LEG_TRANSITION_DONE;
        g_chassis_gantry_transition.active = false;
    }
}

static bool chassis_run_one_gantry_homing(uint32_t axis, uint32_t now_ms)
{
    ChassisLegHome_t *home = &g_chassis_gantry_home[axis];
    const ChassisLegFeedback_t *feedback = &g_chassis_gantry_feedback[axis];
    const bool x_axis = axis == CHASSIS_GANTRY_X;
    const uint32_t elapsed = (uint32_t)(now_ms - g_chassis_gantry_start_ms);
    const float stable_tolerance = (x_axis ? 5.0F : 1.0F) * 0.0174532925F;
    const float zero_tolerance = (x_axis ? 0.1F : 1.0F) * 0.0174532925F;
    if ((elapsed > 5000U) ||
        ((home->state == CHASSIS_LEG_HOME_WAIT_ENABLE) && (elapsed > 500U)))
    {
        return false;
    }
    if (!feedback->fresh && (home->state == CHASSIS_LEG_HOME_WAIT_ENABLE))
    {
        return true;
    }
    if (!feedback->fresh)
    {
        return false;
    }
    if (home->state == CHASSIS_LEG_HOME_WAIT_ENABLE)
    {
        if ((g_chassis_gantry_target_initialized & (1U << axis)) == 0U)
        {
            return true;
        }
        home->state = CHASSIS_LEG_HOME_SEEKING;
        home->feedback_sequence = feedback->sequence;
    }
    if ((home->state < CHASSIS_LEG_HOME_WAIT_DISABLE) &&
        (feedback->state != DM_MOTOR_STATE_ENABLED))
    {
        return false;
    }
    if (home->state == CHASSIS_LEG_HOME_SEEKING)
    {
        if (x_axis && ((uint32_t)(now_ms - g_chassis_gantry_position_ms) >= CHASSIS_STEPPER_PERIOD_MS))
        {
            g_chassis_gantry_position_ms = now_ms;
            if (Stepper_Motor_Set_Speed(&g_chassis.gantry_x_motor,
                    CHASSIS_GANTRY_X_HOMING_DIRECTION * CHASSIS_GANTRY_X_HOMING_SPEED_RAD_S,
                    STEPPER_ACCEL) != HAL_OK)
            {
                return false;
            }
        }
        if (feedback->sequence != home->feedback_sequence)
        {
            home->feedback_sequence = feedback->sequence;
            if (fabsf(feedback->velocity_rad_s) >= stable_tolerance)
            {
                home->verifying = false;
            }
            else if (!home->verifying ||
                (fabsf(feedback->position_rad - home->verify_position_rad) > stable_tolerance))
            {
                home->verifying = true;
                home->verify_position_rad = feedback->position_rad;
                home->verify_start_ms = now_ms;
            }
            else if ((uint32_t)(now_ms - home->verify_start_ms) >= 500U)
            {
                if (x_axis)
                {
                    if ((Stepper_Motor_Set_Speed(&g_chassis.gantry_x_motor, 0, 0U) != HAL_OK) ||
                        (Stepper_Motor_Clear_Position(&g_chassis.gantry_x_motor) != HAL_OK))
                    {
                        return false;
                    }
                }
                else if (DM_Save_Motor_Zero(&hfdcan2, 0x05U, Mit_mode, 0U) != 0U)
                {
                    return false;
                }
                home->command_start_ms = now_ms;
                home->state = CHASSIS_LEG_HOME_WAIT_ZERO;
            }
        }
    }
    else if (home->state == CHASSIS_LEG_HOME_WAIT_ZERO)
    {
        if ((feedback->sequence != home->feedback_sequence) &&
            (fabsf(feedback->position_rad) <= zero_tolerance))
        {
            home->state = CHASSIS_LEG_HOME_WAIT_DISABLE;
            home->feedback_sequence = feedback->sequence;
            home->command_start_ms = now_ms;
            g_chassis_gantry_management_ms = now_ms - CHASSIS_LEG_MANAGEMENT_PERIOD_MS;
        }
        else if ((uint32_t)(now_ms - home->command_start_ms) > 500U)
        {
            return false;
        }
    }
    else if (home->state == CHASSIS_LEG_HOME_WAIT_DISABLE)
    {
        if ((feedback->state == DM_MOTOR_STATE_DISABLED) &&
            (feedback->sequence != home->feedback_sequence))
        {
            home->state = CHASSIS_LEG_HOME_DONE;
            g_chassis.gantry_homing_status[axis] = CHASSIS_LEG_HOMING_SUCCEEDED;
        }
        else if ((uint32_t)(now_ms - home->command_start_ms) > 500U)
        {
            return false;
        }
    }
    if (!x_axis && (home->state < CHASSIS_LEG_HOME_WAIT_DISABLE))
    {
        const float speed = CHASSIS_GANTRY_Z_HOMING_DIRECTION * feedback->velocity_rad_s;
        const float scale = chassis_clamp(
            (0.9F * CHASSIS_LEG_HOMING_SPEED_LIMIT_RAD_S - speed) /
                (0.1F * CHASSIS_LEG_HOMING_SPEED_LIMIT_RAD_S), -1.0F, 1.0F);
        return chassis_gantry_send_torque(CHASSIS_GANTRY_Z_HOMING_DIRECTION *
            CHASSIS_GANTRY_Z_HOMING_TORQUE_NM * scale);
    }
    return true;
}

static void chassis_run_gantry_homing(uint32_t now_ms)
{
    uint8_t active_mask = 0U;
    bool finished = true;
    for (uint32_t axis = 0U; axis < CHASSIS_GANTRY_AXIS_COUNT; ++axis)
    {
        if (g_chassis_gantry_home[axis].state < CHASSIS_LEG_HOME_WAIT_DISABLE)
        {
            active_mask |= (uint8_t)(1U << axis);
        }
    }
    const uint8_t failed_mask = chassis_manage_gantry(now_ms, active_mask);
    for (uint32_t axis = 0U; axis < CHASSIS_GANTRY_AXIS_COUNT; ++axis)
    {
        ChassisLegHome_t *home = &g_chassis_gantry_home[axis];
        if (home->state >= CHASSIS_LEG_HOME_DONE)
        {
            continue;
        }
        if (((failed_mask & (1U << axis)) != 0U) ||
            !chassis_run_one_gantry_homing(axis, now_ms))
        {
            home->state = CHASSIS_LEG_HOME_FAILED;
            g_chassis.gantry_homing_status[axis] = CHASSIS_LEG_HOMING_FAILED;
            (void)chassis_gantry_set_enabled(axis, false);
        }
        if (home->state < CHASSIS_LEG_HOME_DONE)
        {
            finished = false;
        }
    }
    if (finished)
    {
        g_chassis.gantry_transition_status = CHASSIS_LEG_TRANSITION_DONE;
        g_chassis_gantry_transition.active = false;
    }
}
#endif
#endif

/** @brief 在同一临界区复制本周期使用的遥控字段。 */
static ChassisRemoteSnapshot_t chassis_read_remote_snapshot(void)
{
    ChassisRemoteSnapshot_t remote;
    uint32_t channel;

    taskENTER_CRITICAL();
    remote.ready = (RcSystem_IsReady() != 0U) && !remote_ctrl.rc_lost;
    for (channel = 0U; channel < 4U; ++channel)
    {
        remote.channel[channel] = remote_ctrl.rc.ch[channel];
    }
    remote.dial = remote_ctrl.rc.iw;
    remote.sw1 = remote_ctrl.rc.s[REMOTE_SWITCH_SW1];
    taskEXIT_CRITICAL();
    return remote;
}

/* 正常遥控：麦轮与履带 */
/**
 * @brief 将本周期 UART5 遥控快照映射为麦轮及可选履带速度目标。
 * @note CH1=前后、CH0=左右、CH2=旋转，扩展阶段的拨轮控制履带；
 *       速度单位为 m/s、m/s、rad/s，履带目标输出单位为 RPM。
 *       RcSystem 负责 UART5 帧有效性和遥控器离线检测。
 */
static bool chassis_read_remote_command(
    const ChassisRemoteSnapshot_t *remote, bool tracks_enabled,
    float *vx_m_s, float *vy_m_s, float *wz_rad_s,
    float track_speed_reference_rpm[CHASSIS_TRACK_COUNT])
{
    int16_t channel_0;
    int16_t channel_1;
    int16_t channel_2;
    const float linear_scale = CHASSIS_MAX_LINEAR_SPEED_MPS /
        (float)RC_CH_VALUE_MAX;
    const float rotation_scale = CHASSIS_MAX_ROTATION_SPEED_RAD_S /
        (float)RC_CH_VALUE_MAX;

    if ((remote == NULL) || (vx_m_s == NULL) || (vy_m_s == NULL) ||
        (wz_rad_s == NULL) || (track_speed_reference_rpm == NULL) ||
        !remote->ready)
    {
        return false;
    }

    channel_0 = chassis_apply_remote_deadzone(remote->channel[0]);
    channel_1 = chassis_apply_remote_deadzone(remote->channel[1]);
    channel_2 = chassis_apply_remote_deadzone(remote->channel[2]);

    *vx_m_s = chassis_clamp((float)channel_1,
                  -(float)RC_CH_VALUE_MAX,
                  (float)RC_CH_VALUE_MAX) *
        linear_scale;
    *vy_m_s = chassis_clamp((float)channel_0,
                  -(float)RC_CH_VALUE_MAX,
                  (float)RC_CH_VALUE_MAX) *
        linear_scale;
    *wz_rad_s = -chassis_clamp((float)channel_2,
                    -(float)RC_CH_VALUE_MAX,
                    (float)RC_CH_VALUE_MAX) *
        rotation_scale;

    track_speed_reference_rpm[CHASSIS_TRACK_LEFT] = 0.0F;
    track_speed_reference_rpm[CHASSIS_TRACK_RIGHT] = 0.0F;
    if (tracks_enabled)
    {
        const int16_t dial_value = chassis_apply_remote_deadzone(remote->dial);
        const float dial_ratio = -chassis_clamp((float)dial_value,
                                     -(float)RC_CH_VALUE_MAX,
                                     (float)RC_CH_VALUE_MAX) /
            (float)RC_CH_VALUE_MAX;
        chassis_track_speed_to_rpm(dial_ratio * CHASSIS_MAX_TRACK_SPEED_MPS, track_speed_reference_rpm);
    }
    return true;
}

/** @brief 执行遥控麦轮控制；扩展阶段可同时控制履带。 */
static void chassis_run_remote_drive(
    bool tracks_enabled, const ChassisRemoteSnapshot_t *remote)
{
    float vx_m_s;
    float vy_m_s;
    float wz_rad_s;
    float track_reference_rpm[CHASSIS_TRACK_COUNT];
    int16_t wheel_speed_rpm[CHASSIS_WHEEL_COUNT];
    int16_t track_speed_rpm[CHASSIS_TRACK_COUNT];
    bool wheel_feedback_ready;
    bool track_feedback_ready = false;
    uint32_t feedback_now_ms;
    uint8_t track;

    if (!chassis_read_remote_command(remote, tracks_enabled, &vx_m_s,
            &vy_m_s, &wz_rad_s, track_reference_rpm))
    {
        chassis_stop_wheels();
        chassis_stop_tracks();
        return;
    }

    chassis_mecanum_calculate(vx_m_s, vy_m_s, wz_rad_s);

    /* 麦轮及启用的履带反馈共享一次取时，CAN 无法在两组复制之间改写。 */
    taskENTER_CRITICAL();
    feedback_now_ms = DWT_GetTimeMs();
    wheel_feedback_ready = chassis_copy_m3508_feedback_locked(
        g_chassis.wheel_motor, wheel_speed_rpm,
        (uint8_t)CHASSIS_WHEEL_COUNT, feedback_now_ms);
    if (tracks_enabled)
    {
        track_feedback_ready = chassis_copy_m3508_feedback_locked(
            g_chassis.track_motor, track_speed_rpm,
            (uint8_t)CHASSIS_TRACK_COUNT, feedback_now_ms);
    }
    taskEXIT_CRITICAL();

    if (!wheel_feedback_ready ||
        !chassis_update_speed_control(false, wheel_speed_rpm))
    {
        chassis_stop_wheels();
    }

    if (!tracks_enabled)
    {
        chassis_stop_tracks();
        return;
    }

    for (track = 0U; track < (uint8_t)CHASSIS_TRACK_COUNT; ++track)
    {
        g_chassis.track_speed_reference_rpm[track] =
            track_reference_rpm[track];
    }

    if (!track_feedback_ready ||
        !chassis_update_speed_control(true, track_speed_rpm))
    {
        chassis_stop_tracks();
    }
}

#if CHASSIS_LEG_CONTROL_ENABLED
/**
 * @brief 扩展遥控阶段：SW1 选择腿组，CH3 摇杆设置相对零位角度的变化速度。
 * @note SW1=UP 控前腿，DOWN 控后腿，MID 保持原目标；PD 由保持入口执行。
 */
static bool chassis_update_remote_leg_target(
    const ChassisRemoteSnapshot_t *remote)
{
    int16_t channel_3;
    uint32_t first_leg;
    float angle_step;
    uint32_t leg;

    /* 遥控暂不可用时维持已保存目标，不产生新的腿部运动命令。 */
    if ((remote == NULL) || !remote->ready)
    {
        return true;
    }

    if (remote->sw1 == RC_SW_UP)
    {
        first_leg = (uint32_t)CHASSIS_LEG_RIGHT_FRONT;
    }
    else if (remote->sw1 == RC_SW_DOWN)
    {
        first_leg = (uint32_t)CHASSIS_LEG_LEFT_BACK;
    }
    else
    {
        return true;
    }

    channel_3 = chassis_apply_remote_deadzone(remote->channel[3]);
    channel_3 = (int16_t)chassis_clamp((float)channel_3,
        -(float)RC_CH_VALUE_MAX,
        (float)RC_CH_VALUE_MAX);
    angle_step = ((float)channel_3 / (float)RC_CH_VALUE_MAX) *
        CHASSIS_LEG_REMOTE_MAX_SPEED_RAD_S *
        CHASSIS_TASK_PERIOD_S;

    if (!isfinite(angle_step))
    {
        return false;
    }

    for (leg = first_leg; leg < first_leg + 2U; ++leg)
    {
        ChassisLegHome_t *home = &g_chassis_leg_home[leg];
        if (!isfinite(home->target_position_rad))
        {
            return false;
        }

        home->target_position_rad = chassis_leg_clamp_homed_target(
            leg, home->target_position_rad + (((leg == (uint32_t)CHASSIS_LEG_RIGHT_FRONT) || (leg == (uint32_t)CHASSIS_LEG_RIGHT_BACK)) ? 1.0F : -1.0F) * angle_step);
    }

    return true;
}


/* 通用动作执行：前后腿、麦轮、履带和龙门架X/Z */
bool ChassisAction_IsGantry(ChassisActionId_e action)
{
    return (action >= CHASSIS_ACTION_GANTRY_EXTEND) &&
        (action <= CHASSIS_ACTION_GANTRY_RETURN);
}

uint32_t ChassisAction_Get(ChassisActionId_e action,
    const ChassisActionCommand_t **commands)
{
    const ChassisActionCommand_t *selected;
    uint32_t count;

    switch (action)
    {
    case CHASSIS_ACTION_INITIAL:
    case CHASSIS_ACTION_STARTUP:
        selected = g_chassis_initial_action;
        count = (uint32_t)(sizeof(g_chassis_initial_action) / sizeof(*selected));
        break;
    case CHASSIS_ACTION_GROUND:
        selected = g_chassis_ground_action;
        count = (uint32_t)(sizeof(g_chassis_ground_action) / sizeof(*selected));
        break;
    case CHASSIS_ACTION_STEP_UP:
        selected = g_chassis_step_up_action;
        count = (uint32_t)(sizeof(g_chassis_step_up_action) / sizeof(*selected));
        break;
    case CHASSIS_ACTION_GANTRY_EXTEND:
        selected = g_chassis_gantry_extend_action;
        count = (uint32_t)(sizeof(g_chassis_gantry_extend_action) / sizeof(*selected));
        break;
    case CHASSIS_ACTION_GANTRY_INSTALL:
        selected = g_chassis_gantry_install_action;
        count = (uint32_t)(sizeof(g_chassis_gantry_install_action) / sizeof(*selected));
        break;
    case CHASSIS_ACTION_GANTRY_RETURN:
        selected = g_chassis_gantry_return_action;
        count = (uint32_t)(sizeof(g_chassis_gantry_return_action) / sizeof(*selected));
        break;
    default:
        return 0U;
    }
    if ((count != 0U) &&
        (selected[count - 1U].target == CHASSIS_ACTION_TARGET_COUNT))
    {
        --count;
    }
    if (commands != NULL)
    {
        *commands = selected;
    }
    return count;
}

/** @brief 动作速度交给原闭环；麦轮零速时继续闭环，履带零速时清零输出。 */
static bool chassis_run_action_drive(bool tracks)
{
    const float speed_m_s = tracks ? g_chassis_action.track_speed_m_s : g_chassis_action.wheel_speed_m_s;
    const uint8_t count = tracks ? (uint8_t)CHASSIS_TRACK_COUNT : (uint8_t)CHASSIS_WHEEL_COUNT;
    DJI_Motor_Info_t *motor = tracks ? g_chassis.track_motor : g_chassis.wheel_motor;
    bool *pid_active = tracks ? &g_chassis_action.track_pid_active : &g_chassis_action.wheel_pid_active;
    int16_t feedback_rpm[CHASSIS_WHEEL_COUNT];

    *pid_active = false;
    if (tracks)
    {
        chassis_track_speed_to_rpm(speed_m_s, g_chassis.track_speed_reference_rpm);
    }
    else
    {
        chassis_mecanum_calculate(speed_m_s, 0.0F, 0.0F);
    }

    if (tracks && (speed_m_s == 0.0F))
    {
        chassis_stop_tracks();
        return true;
    }
    if (!chassis_read_m3508_feedback(motor, feedback_rpm, count) ||
        !chassis_update_speed_control(tracks, feedback_rpm))
    {
        if (tracks)
        {
            chassis_stop_tracks();
        }
        else
        {
            chassis_stop_wheels();
        }
        return false;
    }
    *pid_active = true;
    return true;
}

/** @brief 共用动作时序；四腿动作锁存腿位置，龙门架动作独立保存进度。 */
static bool ChassisAction_Start(
    ChassisAction_t *action,
    const ChassisActionCommand_t commands[],
    uint32_t command_count,
    const ChassisLegFeedback_t feedback[CHASSIS_LEG_COUNT],
    uint32_t now_ms)
{
    uint32_t end_ms[CHASSIS_ACTION_TARGET_COUNT] = {0U};
    uint32_t duration_ms = 0U;
    uint32_t index;

    if ((commands == NULL) || (command_count == 0U))
    {
        return false;
    }
    for (index = 0U; index < command_count; ++index)
    {
        const ChassisActionCommand_t *command = &commands[index];
        const uint32_t target = (uint32_t)command->target;
        if ((target >= (uint32_t)CHASSIS_ACTION_TARGET_COUNT) ||
            ((feedback == NULL) != (target >= (uint32_t)CHASSIS_ACTION_GANTRY_X_ANGLE)) ||
            !isfinite(command->value) || (command->start_ms > INT32_MAX) ||
            (command->move_ms > INT32_MAX - command->start_ms) ||
            (command->hold_ms > INT32_MAX - command->start_ms - command->move_ms) ||
            ((command->move_ms == 0U) &&
                ((target < (uint32_t)CHASSIS_ACTION_WHEEL_SPEED) ||
                    (target >= (uint32_t)CHASSIS_ACTION_GANTRY_X_ANGLE) ||
                    (command->hold_ms == 0U))))
        {
            return false;
        }
        if ((command->start_ms < end_ms[target]) ||
            ((index > 0U) && (command->start_ms < commands[index - 1U].start_ms)))
        {
            return false;
        }
        end_ms[target] = command->start_ms + command->move_ms + command->hold_ms;
        if (end_ms[target] > duration_ms)
        {
            duration_ms = end_ms[target];
        }
    }

    *action = (ChassisAction_t){
        .commands = commands,
        .command_count = command_count,
        .start_ms = now_ms,
        .duration_ms = duration_ms,
    };
    for (index = 0U; (feedback != NULL) && (index < (uint32_t)CHASSIS_LEG_COUNT); ++index)
    {
        g_chassis_leg_home[index].target_position_rad = feedback[index].position_rad;
    }
    return true;
}

/** @brief 六通道按时更新：腿锁存反馈末位，X/Z保持目标，麦轮零速闭环，履带零电流。 */
static bool ChassisAction_Update(
    ChassisAction_t *action,
    const ChassisLegFeedback_t feedback[CHASSIS_LEG_COUNT],
    uint32_t now_ms,
    bool *finished)
{
    const uint32_t elapsed_ms = (uint32_t)(now_ms - action->start_ms);
    uint32_t target;

    if ((finished == NULL) || (action->commands == NULL))
    {
        return false;
    }
    while ((action->next_command < action->command_count) &&
        (elapsed_ms >=
            action->commands[action->next_command].start_ms))
    {
        const ChassisActionCommand_t *command =
            &action->commands[action->next_command++];
        ChassisActionChannel_t *state = &action->channel[command->target];

        state->command = command;
        state->finished = false;
        if (command->target < CHASSIS_ACTION_WHEEL_SPEED)
        {
            const uint32_t first = (command->target == CHASSIS_ACTION_FRONT_ANGLE) ? (uint32_t)CHASSIS_LEG_RIGHT_FRONT : (uint32_t)CHASSIS_LEG_LEFT_BACK;
            state->start_position_rad[0] = feedback[first].position_rad;
            state->start_position_rad[1] = feedback[first + 1U].position_rad;
        }
        else if (command->target >= CHASSIS_ACTION_GANTRY_X_ANGLE)
        {
            const uint32_t axis = command->target - CHASSIS_ACTION_GANTRY_X_ANGLE;
            state->start_position_rad[0] = g_chassis_gantry_feedback[axis].position_rad;
        }
    }

    for (target = 0U; target < (uint32_t)CHASSIS_ACTION_TARGET_COUNT; ++target)
    {
        ChassisActionChannel_t *state = &action->channel[target];
        const ChassisActionCommand_t *command = state->command;
        if ((command == NULL) || state->finished)
        {
            continue;
        }

        const uint32_t elapsed = elapsed_ms - command->start_ms;
        state->finished = elapsed >= command->move_ms + command->hold_ms;
        if (target < (uint32_t)CHASSIS_ACTION_WHEEL_SPEED)
        {
            const uint32_t first = (target == (uint32_t)CHASSIS_ACTION_FRONT_ANGLE) ? (uint32_t)CHASSIS_LEG_RIGHT_FRONT : (uint32_t)CHASSIS_LEG_LEFT_BACK;
            const bool moving = elapsed < command->move_ms;
            uint32_t member;

            for (member = 0U; member < 2U; ++member)
            {
                const uint32_t leg = first + member;
                const float goal = chassis_leg_position_from_homed_angle(leg, command->value);
                const float delta = goal - state->start_position_rad[member];
                g_chassis_leg_home[leg].target_position_rad = state->finished ? feedback[leg].position_rad : (moving ? state->start_position_rad[member] + delta * (float)elapsed / (float)command->move_ms : goal);
                action->leg_velocity_rad_s[leg] = (!state->finished && moving) ? delta * 1000.0F / (float)command->move_ms : 0.0F;
            }
        }
        else if (target >= CHASSIS_ACTION_GANTRY_X_ANGLE)
        {
            const uint32_t axis = target - CHASSIS_ACTION_GANTRY_X_ANGLE;
            const bool moving = elapsed < command->move_ms;
            const float delta = command->value - state->start_position_rad[0];
            g_chassis.gantry_target_position_rad[axis] = moving ?
                state->start_position_rad[0] + delta * (float)elapsed / (float)command->move_ms :
                command->value;
            g_chassis.gantry_target_velocity_rad_s[axis] = moving ?
                delta * 1000.0F / (float)command->move_ms : 0.0F;
        }
        else
        {
            const bool tracks = target == (uint32_t)CHASSIS_ACTION_TRACK_SPEED;
            const float limit = tracks ? CHASSIS_MAX_TRACK_SPEED_MPS : CHASSIS_MAX_LINEAR_SPEED_MPS;
            float *speed = tracks ? &action->track_speed_m_s : &action->wheel_speed_m_s;
            *speed = state->finished ? 0.0F : chassis_clamp(command->value, -limit, limit);
        }
    }

    if ((feedback != NULL) &&
        (!chassis_run_action_drive(false) || !chassis_run_action_drive(true)))
    {
        return false;
    }
    *finished = elapsed_ms >= action->duration_ms;
    return true;
}

#if CHASSIS_GANTRY_CONTROL_ENABLED
static void chassis_start_gantry_action(ChassisActionId_e action, uint32_t now_ms)
{
    g_chassis_gantry_transition = (ChassisLegTransition_t){
        .active = true, .phase = CHASSIS_CONTROL_ACTION,
        .action = action, .phase_start_ms = now_ms,
    };
    g_chassis_gantry_action = (ChassisAction_t){0};
    g_chassis.gantry_transition_status = CHASSIS_LEG_TRANSITION_RUNNING;
    if (ChassisAction_Get(action, NULL) == 0U)
    {
        g_chassis_gantry_transition.active = false;
        g_chassis.gantry_transition_status = CHASSIS_LEG_TRANSITION_DONE;
    }
    else if (g_chassis_gantry_x_speed_mode)
    {
        if (Stepper_Motor_Set_Speed(&g_chassis.gantry_x_motor, 0.0F, 0U) != HAL_OK)
        {
            g_chassis.gantry_fault = true;
            chassis_stop_gantry();
            return;
        }
        g_chassis_gantry_x_speed_mode = false;
        g_chassis_gantry_position_ms = now_ms;
    }
}

/* 与底盘各组独立推进；只有明确下电才同时撤销龙门架使能。 */
static void chassis_gantry_step(uint32_t now_ms, bool manual_allowed)
{
    bool stop;
    taskENTER_CRITICAL();
    stop = g_chassis_gantry_stop_requested;
    g_chassis_gantry_stop_requested = false;
    taskEXIT_CRITICAL();
    chassis_read_gantry_feedback();
    if (stop || ((g_chassis_requested_phase == CHASSIS_CONTROL_MOVE_TO_GROUND) &&
        (g_chassis_leg_transition.motion_finished ||
            (g_chassis.leg_transition_status == CHASSIS_LEG_TRANSITION_FAILED))))
    {
        if (g_chassis.gantry_enabled || g_chassis_gantry_transition.active)
        {
            chassis_stop_gantry();
        }
    }
    if (g_chassis_gantry_transition.active &&
        (g_chassis_gantry_transition.phase == CHASSIS_CONTROL_GANTRY_HOMING))
    {
        chassis_run_gantry_homing(now_ms);
        return;
    }
    const float manual_speed = manual_allowed ? g_chassis.gantry_x_manual_speed_rad_s : 0.0F;
    if (!chassis_control_gantry(now_ms, manual_speed))
    {
        g_chassis.gantry_fault = true;
        if (g_chassis.gantry_enabled || g_chassis_gantry_transition.active)
        {
            chassis_stop_gantry();
        }
        return;
    }
    if (!g_chassis_gantry_transition.active || g_chassis.gantry_fault ||
        (g_chassis_gantry_target_initialized != 0x03U))
    {
        return;
    }
    if (g_chassis_gantry_action.commands == NULL)
    {
        const ChassisActionCommand_t *commands;
        const uint32_t count = ChassisAction_Get(g_chassis_gantry_transition.action, &commands);
        if (!ChassisAction_Start(&g_chassis_gantry_action, commands, count, NULL, now_ms))
        {
            g_chassis.gantry_fault = true;
            chassis_stop_gantry();
            return;
        }
    }
    bool finished;
    if (!ChassisAction_Update(&g_chassis_gantry_action, NULL, now_ms, &finished))
    {
        g_chassis.gantry_fault = true;
        chassis_stop_gantry();
        return;
    }
    if (finished)
    {
        g_chassis_gantry_transition.active = false;
        g_chassis.gantry_transition_status = CHASSIS_LEG_TRANSITION_DONE;
    }
}
#endif

/* 自动动作：初始位置、下降、上台阶共用启动和收尾。 */
/** @brief 每个阶段边沿只初始化一次，并锁存本次动作编号。 */
static void chassis_start_leg_transition(ChassisControlPhase_e phase,
    uint32_t now_ms)
{
    g_chassis_leg_transition.active = true;
    g_chassis_leg_transition.motion_finished = false;
    g_chassis_leg_transition.phase = phase;
    g_chassis_leg_transition.action = (phase == CHASSIS_CONTROL_MOVE_TO_GROUND) ? CHASSIS_ACTION_GROUND : g_chassis.requested_action;
    g_chassis_leg_transition.phase_start_ms = now_ms;
    g_chassis_leg_transition.disable_start_ms = 0U;
    g_chassis_action = (ChassisAction_t){0};
    /* 清除旧动作后沿用原有停止入口。 */
    chassis_stop_wheels();
    chassis_stop_tracks();
    g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_RUNNING;

    if (((g_chassis_leg_transition.action == CHASSIS_ACTION_INITIAL) ||
            (g_chassis_leg_transition.action == CHASSIS_ACTION_STARTUP)) &&
        (g_chassis_legs_disabled || g_chassis.leg_fault))
    {
        /* 上电、着地失能或运行故障后，MID->UP 必须重新确认四腿使能。 */
        chassis_reset_leg_management_tracking();
    }
    else
    {
        g_chassis_leg_management.management_started = false;
    }

    if ((phase == CHASSIS_CONTROL_MOVE_TO_GROUND) &&
        g_chassis_legs_disabled)
    {
        /* 四腿已失能时，MIN->DOWN 只确认失能状态，不重新使能或移动。 */
        g_chassis_leg_transition.motion_finished = true;
    }
}

/**
 * @brief 共用动作执行器；下降结束确认失能，其余动作结束保持腿位置。
 * @return false 表示反馈、控制或使能/失能确认故障。
 */
static bool chassis_run_leg_transition(ChassisControlPhase_e phase,
    uint32_t now_ms)
{
    ChassisLegTransition_t *transition = &g_chassis_leg_transition;
    ChassisLegFeedback_t feedback[CHASSIS_LEG_COUNT];
    const bool keep_enabled = (phase == CHASSIS_CONTROL_ACTION);
    bool waiting_disable;
    bool all_ready = true;
    bool finished = false;
    uint32_t leg;

    if (!transition->active || (transition->phase != phase) ||
        ((phase == CHASSIS_CONTROL_ACTION) &&
            (transition->action != g_chassis.requested_action)))
    {
        chassis_start_leg_transition(phase, now_ms);
    }
    if ((transition->action == CHASSIS_ACTION_STEP_UP) &&
        (g_chassis.leg_fault || g_chassis_legs_disabled))
    {
        return false;
    }
    waiting_disable = !keep_enabled && transition->motion_finished;

    /* 一个周期只取一份四腿反馈，供使能/失能确认及轨迹控制共用。 */
    chassis_read_leg_feedback_batch(feedback);
    for (leg = 0U; leg < (uint32_t)CHASSIS_LEG_COUNT; ++leg)
    {
        const uint8_t leg_bit = (uint8_t)(1U << leg);
        if (waiting_disable)
        {
            if (!chassis_leg_state_confirmed(leg, &feedback[leg], DM_MOTOR_STATE_DISABLED))
            {
                all_ready = false;
            }
            continue;
        }
        if (!feedback[leg].valid || !isfinite(feedback[leg].torque_nm))
        {
            return false;
        }
        if ((transition->action == CHASSIS_ACTION_INITIAL) ||
            (transition->action == CHASSIS_ACTION_STARTUP))
        {
            if ((feedback[leg].state != DM_MOTOR_STATE_ENABLED) ||
                ((g_chassis_legs_disabled || g_chassis.leg_fault) &&
                    !chassis_leg_state_confirmed(leg, &feedback[leg], DM_MOTOR_STATE_ENABLED)))
            {
                all_ready = false;
            }
            else
            {
                if ((g_chassis_leg_management.target_initialized_mask & leg_bit) == 0U)
                {
                    g_chassis_leg_home[leg].target_position_rad = feedback[leg].position_rad;
                }
                g_chassis_leg_management.target_initialized_mask |= leg_bit;
            }
        }
        else if (feedback[leg].state != DM_MOTOR_STATE_ENABLED)
        {
            return false;
        }
    }

    if (waiting_disable)
    {
        if (transition->disable_start_ms == 0U)
        {
            transition->disable_start_ms = now_ms;
        }
        if (all_ready)
        {
            g_chassis_legs_disabled = true;
            g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_DONE;
            return true;
        }
        return (uint32_t)(now_ms - transition->disable_start_ms) <= 500U; /* 等待失能 500 ms。 */
    }
    if (keep_enabled)
    {
        if (!all_ready)
        {
            return (uint32_t)(now_ms - transition->phase_start_ms) <= 500U; /* 等待使能 500 ms。 */
        }
        g_chassis_legs_disabled = false;
        g_chassis.leg_fault = false;
        if (g_chassis.leg_transition_status == CHASSIS_LEG_TRANSITION_DONE)
        {
            return chassis_control_leg_targets(feedback, NULL, false) &&
                chassis_run_action_drive(false);
        }
    }

    if (g_chassis_action.commands == NULL)
    {
        const ChassisActionCommand_t *commands;
        const uint32_t command_count =
            ChassisAction_Get(transition->action, &commands);

        if ((command_count == 0U) ||
            !ChassisAction_Start(&g_chassis_action, commands, command_count, feedback, now_ms))
        {
            return false;
        }
    }

    // 原动作控制调用，保留回退：
    // if (!ChassisAction_Update(feedback, now_ms, &finished) ||
    //     !chassis_control_leg_targets(feedback, g_chassis_action.leg_velocity_rad_s))
    if (!ChassisAction_Update(&g_chassis_action, feedback, now_ms, &finished) ||
        !chassis_control_leg_targets(feedback, g_chassis_action.leg_velocity_rad_s, false))
    {
        return false;
    }

    if (!finished)
    {
        return true;
    }

    /* 动作结束：腿锁存反馈，X/Z保持目标，麦轮零速闭环，履带零电流。 */
    g_chassis_action.commands = NULL;
    if (keep_enabled)
    {
        g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_DONE;
    }
    else
    {
        transition->motion_finished = true;
        g_chassis_leg_management.management_started = false;
    }
    return true;
}
#endif

/* 底盘单周期总流程 */
/** @brief 一个周期按 SW2 阶段执行归零、姿态运动或底盘控制。 */
static ChassisControlPhase_e chassis_task_step(ChassisControlPhase_e phase, uint32_t now_ms)
{
#if CHASSIS_LEG_CONTROL_ENABLED
#if CHASSIS_GANTRY_CONTROL_ENABLED
    const bool gantry_motion = (phase == CHASSIS_CONTROL_ACTION) &&
        ChassisAction_IsGantry(g_chassis.requested_action);
#else
    const bool gantry_motion = false;
#endif
    const bool motion_phase =
        ((phase == CHASSIS_CONTROL_ACTION) && !gantry_motion) ||
        (phase == CHASSIS_CONTROL_MOVE_TO_GROUND);
    const bool automatic_phase = (phase == CHASSIS_CONTROL_HOMING) ||
        (phase == CHASSIS_CONTROL_GANTRY_HOMING) || motion_phase || gantry_motion;
    const bool use_suspension = (phase == CHASSIS_CONTROL_ACTIVE) &&
        g_chassis.leg_suspension_enabled;
    uint8_t active_leg_mask = 0U;
    uint8_t failed_leg_mask;

    /* 自动流程保留原事件计时顺序，正常控制复用主循环时间。 */
    if (automatic_phase)
    {
        now_ms = DWT_GetTimeMs();
    }
#else
    const bool automatic_phase = false;
    (void)now_ms;
#endif

    chassis_set_zero_current();
#if CHASSIS_LEG_CONTROL_ENABLED
    if (phase == CHASSIS_CONTROL_STOP)
    {
        chassis_stop_base();
        (void)chassis_send_current();
        return phase;
    }
    if (!use_suspension || g_chassis.leg_fault || g_chassis_legs_disabled)
    {
        chassis_reset_leg_suspension();
    }
    if (!motion_phase)
    {
        g_chassis_leg_transition.active = false;
    }

    if (phase == CHASSIS_CONTROL_HOMING)
    {
        chassis_stop_wheels();
        chassis_stop_tracks();

        if (g_chassis.leg_transition_status == CHASSIS_LEG_TRANSITION_RUNNING)
        {
            active_leg_mask = chassis_run_leg_homing(now_ms);
        }
    }
    else if (motion_phase)
    {
        chassis_stop_wheels();
        chassis_stop_tracks();

        if (g_chassis.leg_fault &&
            ((phase != CHASSIS_CONTROL_ACTION) ||
                (g_chassis.leg_transition_status == CHASSIS_LEG_TRANSITION_FAILED)))
        {
            /* 运行故障后须新的 MID->UP 恢复，归零结果不参与门控。 */
            g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_FAILED;
            chassis_stop_base();
            (void)chassis_send_current();
            return CHASSIS_CONTROL_STOP;
        }

        /* 由姿态函数按阶段初始化并检查反馈、更新轨迹，再统一管理使能。 */
        if (!chassis_run_leg_transition(phase, now_ms))
        {
            g_chassis.leg_fault = true;
            chassis_stop_base();
            (void)chassis_send_current();
            return CHASSIS_CONTROL_STOP;
        }
        if ((g_chassis.leg_fault &&
                (g_chassis.leg_transition_status == CHASSIS_LEG_TRANSITION_FAILED)) ||
            ((phase == CHASSIS_CONTROL_MOVE_TO_GROUND) &&
                g_chassis_leg_transition.motion_finished))
        {
            active_leg_mask = 0U;
        }
        else
        {
            active_leg_mask = (uint8_t)CHASSIS_LEG_HOME_ALL_MASK;
        }
    }
#endif

    if (!automatic_phase
#if CHASSIS_LEG_CONTROL_ENABLED
        || gantry_motion || (phase == CHASSIS_CONTROL_GANTRY_HOMING)
#endif
    )
    {
#if CHASSIS_LEG_CONTROL_ENABLED
        if (((phase == CHASSIS_CONTROL_ACTIVE) ||
                (phase == CHASSIS_CONTROL_EXTENDED)) &&
            g_chassis_legs_disabled && !g_chassis.leg_fault)
        {
            /* 正常落地失能后须先回初始位；腿故障本身不封锁其他电机组。 */
            phase = CHASSIS_CONTROL_LOCKED;
        }
#endif

        if ((phase == CHASSIS_CONTROL_ACTIVE) ||
            (phase == CHASSIS_CONTROL_EXTENDED))
        {
            const ChassisRemoteSnapshot_t remote = chassis_read_remote_snapshot();

            chassis_run_remote_drive(phase == CHASSIS_CONTROL_EXTENDED, &remote);
#if CHASSIS_LEG_CONTROL_ENABLED
            if (!g_chassis.leg_fault && !g_chassis_legs_disabled &&
                (phase == CHASSIS_CONTROL_EXTENDED) &&
                !chassis_update_remote_leg_target(&remote))
            {
                chassis_fail_legs();
            }
#endif
        }
        else
        {
            chassis_stop_wheels();
            chassis_stop_tracks();
#if CHASSIS_LEG_CONTROL_ENABLED
            if (gantry_motion && !g_chassis_legs_disabled)
            {
                g_chassis_action.wheel_speed_m_s = 0.0F;
                (void)chassis_run_action_drive(false);
            }
#endif
        }

#if CHASSIS_LEG_CONTROL_ENABLED
        if (!g_chassis.leg_fault && !g_chassis_legs_disabled)
        {
            // 原保持调用，保留回退：
            // if (!chassis_hold_homed_legs())
            if (!chassis_hold_homed_legs(use_suspension))
            {
                chassis_fail_legs();
            }
            else
            {
                active_leg_mask = (uint8_t)CHASSIS_LEG_HOME_ALL_MASK;
            }
        }
#endif
    }

#if CHASSIS_LEG_CONTROL_ENABLED
    /* 各阶段只计算使能范围，沿用原管理函数统一发送并保留故障分类。 */
    failed_leg_mask = chassis_manage_legs(now_ms, active_leg_mask);
    if ((phase == CHASSIS_CONTROL_HOMING) &&
        (g_chassis.leg_transition_status == CHASSIS_LEG_TRANSITION_RUNNING))
    {
        bool all_finished = true;
        uint32_t leg;

        for (leg = 0U; leg < (uint32_t)CHASSIS_LEG_COUNT; ++leg)
        {
            if (g_chassis_leg_home[leg].state >= CHASSIS_LEG_HOME_DONE)
            {
                continue;
            }
            if ((failed_leg_mask & (1U << leg)) != 0U)
            {
                chassis_fail_leg_homing(leg);
            }
            else
            {
                all_finished = false;
            }
        }
        if (all_finished)
        {
            /* 只发布动作结束；成功或失败由四台电机各自记录。 */
            g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_DONE;
        }
    }
    else if ((failed_leg_mask != 0U) && (motion_phase || !g_chassis_legs_disabled))
    {
        if (motion_phase)
        {
            g_chassis.leg_fault = true;
            chassis_stop_base();
            (void)chassis_send_current();
            return CHASSIS_CONTROL_STOP;
        }
        chassis_fail_legs();
    }
#endif
    if (!chassis_send_current())
    {
        /* 自动动作保留当前DJ电流重试；普通控制清零并复位PID后重试。 */
        if (!automatic_phase)
        {
            chassis_reset_pid();
            chassis_set_zero_current();
        }
        (void)chassis_send_current();
    }
    return phase;
}

/* CAN 接收接口 */
void ChassisTask_OnCan1Rx(uint32_t identifier,
    uint8_t *data,
    uint32_t data_len)
{
    ChassisWheel_e wheel;

    if ((data == NULL) || (data_len != FDCAN_DLC_BYTES_8))
    {
        return;
    }

    switch (identifier)
    {
    case Chassis_3508_Motor1_RxID:
        wheel = CHASSIS_WHEEL_RIGHT_FRONT;
        break;
    case Chassis_3508_Motor2_RxID:
        wheel = CHASSIS_WHEEL_LEFT_FRONT;
        break;
    case Chassis_3508_Motor3_RxID:
        wheel = CHASSIS_WHEEL_LEFT_BACK;
        break;
    case Chassis_3508_Motor4_RxID:
        wheel = CHASSIS_WHEEL_RIGHT_BACK;
        break;
    default:
        return;
    }

    DJI_Motor_Info_Update(&g_chassis.wheel_motor[wheel], data, data_len);
}

void ChassisTask_OnCan2Rx(uint32_t identifier,
    const uint8_t *data,
    uint32_t data_len)
{
    if ((data == NULL) || (data_len != FDCAN_DLC_BYTES_8))
    {
        return;
    }
    if ((identifier == g_chassis.gantry_z_motor.ID_Set.RxIdentifier) &&
        ((data[0] & 0x0FU) == g_chassis.gantry_z_motor.ID_Set.TxIdentifier))
    {
        DM_Motor_Info_Update(&g_chassis.gantry_z_motor, data, data_len);
        return;
    }
#if CHASSIS_LEG_CONTROL_ENABLED
    uint32_t leg;

    for (leg = 0U; leg < (uint32_t)CHASSIS_LEG_COUNT; ++leg)
    {
        DM_Motor_Info_t *motor = &g_chassis.leg_motor[leg];
        if ((identifier == motor->ID_Set.RxIdentifier) &&
            ((uint32_t)(data[0] & 0x0FU) == motor->ID_Set.TxIdentifier))
        {
            DM_Motor_Info_Update(motor, data, data_len);
            return;
        }
    }
#else
    /* 保留 CAN2 回调接口；屏蔽腿控制期间不解析 4340 反馈。 */
    (void)identifier;
    (void)data;
    (void)data_len;
#endif
}

void ChassisTask_OnCan3Rx(uint32_t identifier,
    uint8_t *data,
    uint32_t data_len)
{
    uint32_t track;

    if ((data == NULL) || (data_len != FDCAN_DLC_BYTES_8))
    {
        return;
    }
    for (track = 0U; track < (uint32_t)CHASSIS_TRACK_COUNT; ++track)
    {
        if (identifier == g_chassis.track_motor[track].ID_Set.RxIdentifier)
        {
            DJI_Motor_Info_Update(&g_chassis.track_motor[track], data, data_len);
            return;
        }
    }
}

/* 阶段通知与任务运行 */
/** @brief 只检查执行进度，不读取遥控器或选择新的控制阶段。 */
static bool chassis_phase_running(ChassisControlPhase_e phase)
{
#if CHASSIS_LEG_CONTROL_ENABLED
#if CHASSIS_GANTRY_CONTROL_ENABLED
    if (g_chassis.gantry_transition_status == CHASSIS_LEG_TRANSITION_RUNNING)
    {
        return true;
    }
    if ((phase == CHASSIS_CONTROL_GANTRY_HOMING) ||
        ((phase == CHASSIS_CONTROL_ACTION) && ChassisAction_IsGantry(g_chassis.requested_action)))
    {
        return g_chassis.gantry_transition_status == CHASSIS_LEG_TRANSITION_IDLE;
    }
#endif
    if ((phase == CHASSIS_CONTROL_HOMING) ||
        (phase == CHASSIS_CONTROL_ACTION) ||
        (phase == CHASSIS_CONTROL_MOVE_TO_GROUND))
    {
        return (g_chassis.leg_transition_status != CHASSIS_LEG_TRANSITION_DONE) &&
            (g_chassis.leg_transition_status != CHASSIS_LEG_TRANSITION_FAILED);
    }
#else
    (void)phase;
#endif
    return false;
}

void ChassisTask_Notify(ChassisControlPhase_e phase)
{
    if ((uint32_t)phase > (uint32_t)CHASSIS_CONTROL_STOP)
    {
        phase = CHASSIS_CONTROL_LOCKED;
    }
#if !CHASSIS_GANTRY_CONTROL_ENABLED
    if (phase == CHASSIS_CONTROL_GANTRY_HOMING)
    {
        phase = CHASSIS_CONTROL_LOCKED;
    }
#endif
    g_chassis_requested_phase = phase;
#if CHASSIS_LEG_CONTROL_ENABLED && CHASSIS_GANTRY_CONTROL_ENABLED
    if (phase == CHASSIS_CONTROL_STOP)
    {
        g_chassis_gantry_stop_requested = true;
    }
#endif

    if (g_chassis_task_thread != NULL)
    {
        (void)osThreadFlagsSet(g_chassis_task_thread, CHASSIS_TASK_NOTIFY_WAKE);
    }
}

void ChassisTask_Run(void)
{
    TickType_t wake_time = xTaskGetTickCount();
    uint32_t period_remainder = 0U;
    ChassisControlPhase_e requested_phase = CHASSIS_CONTROL_LOCKED;
    uint32_t last_input_ms = 0U;
    bool input_seen = false;

    configASSERT((CHASSIS_TASK_FREQUENCY_HZ > 0U) &&
        (CHASSIS_TASK_FREQUENCY_HZ <= (uint32_t)configTICK_RATE_HZ));
    g_chassis_task_thread = osThreadGetId();
    chassis_set_zero_current();
    (void)chassis_send_current();
    chassis_stop_gantry();

    for (;;)
    {
        const uint32_t notification = osThreadFlagsWait(
            CHASSIS_TASK_NOTIFY_MASK, osFlagsWaitAny, 0U);
        const uint32_t now_ms = DWT_GetTimeMs();
        ChassisControlPhase_e phase = g_chassis.applied_phase;
        bool input_alive;
        bool running;
        bool entering;

        if (((notification & osFlagsError) == 0U) &&
            ((notification & CHASSIS_TASK_NOTIFY_WAKE) != 0U))
        {
            requested_phase = g_chassis_requested_phase;
            last_input_ms = now_ms;
            input_seen = true;
        }
        input_alive = input_seen &&
            ((uint32_t)(now_ms - last_input_ms) <= 2U);
        running = chassis_phase_running(phase);
        /* 普通动作和归零都不抢占；明确下电请求可立即中断自动动作。 */
        entering = input_alive &&
            (requested_phase != g_chassis.applied_phase) &&
            (!running || (requested_phase == CHASSIS_CONTROL_STOP));

        if (entering)
        {
            phase = requested_phase;
#if CHASSIS_LEG_CONTROL_ENABLED
            if (phase == CHASSIS_CONTROL_HOMING)
            {
                chassis_start_leg_homing(DWT_GetTimeMs());
            }
#if CHASSIS_GANTRY_CONTROL_ENABLED
            else if (phase == CHASSIS_CONTROL_GANTRY_HOMING)
            {
                chassis_start_gantry_homing(now_ms);
            }
#endif
            else if (phase == CHASSIS_CONTROL_MOVE_TO_GROUND)
            {
                g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_IDLE;
            }
#endif
        }
        else if (!running &&
            (!input_alive ||
                ((phase != CHASSIS_CONTROL_ACTIVE) &&
                    (phase != CHASSIS_CONTROL_EXTENDED) &&
                    (phase != CHASSIS_CONTROL_MID_READY))))
        {
            /*
             * 通知过期只暂停手动输出，不丢失已接收阶段。
             * 自动流程已经结束时也不再次初始化同一个动作。
             */
            phase = CHASSIS_CONTROL_LOCKED;
        }

#if CHASSIS_LEG_CONTROL_ENABLED && CHASSIS_GANTRY_CONTROL_ENABLED
        if (input_alive && (requested_phase == CHASSIS_CONTROL_ACTION) &&
            (g_chassis.gantry_transition_status == CHASSIS_LEG_TRANSITION_IDLE))
        {
            if ((g_chassis.requested_action == CHASSIS_ACTION_STARTUP) &&
                !g_chassis.gantry_enabled)
            {
                g_chassis.gantry_fault = false;
                chassis_prepare_gantry(now_ms, true);
                chassis_start_gantry_action(CHASSIS_ACTION_GANTRY_RETURN, now_ms);
            }
            else if (ChassisAction_IsGantry(g_chassis.requested_action))
            {
                chassis_start_gantry_action(g_chassis.requested_action, now_ms);
            }
        }
#endif
        if ((uint32_t)(now_ms - g_chassis_stepper_query_ms) >= CHASSIS_STEPPER_PERIOD_MS)
        {
            g_chassis_stepper_query_ms = now_ms;
            Stepper_Motor_Call_Info(&g_chassis.gantry_x_motor);
#if !CHASSIS_GANTRY_CONTROL_ENABLED
            chassis_read_gantry_feedback();
            /* 执行关闭仍明确失能，避免驱动板继续执行上次保存的运动命令。 */
            chassis_stop_gantry();
#endif
        }
        phase = chassis_task_step(phase, now_ms);
#if CHASSIS_LEG_CONTROL_ENABLED && CHASSIS_GANTRY_CONTROL_ENABLED
        chassis_gantry_step(now_ms, input_alive && !chassis_phase_running(phase));
#endif
        if (entering || (phase == CHASSIS_CONTROL_STOP))
        {
            /* 执行过本次阶段后才发布，避免 input 误读旧 DONE/FAILED。 */
            taskENTER_CRITICAL();
            g_chassis.applied_phase = phase;
            taskEXIT_CRITICAL();
        }
        /* 按目标频率累积 Tick；500 Hz 在当前 1 ms Tick 下对应 2 Tick。 */
        period_remainder += (uint32_t)configTICK_RATE_HZ;
        const TickType_t period_ticks =
            (TickType_t)(period_remainder / CHASSIS_TASK_FREQUENCY_HZ);
        period_remainder %= CHASSIS_TASK_FREQUENCY_HZ;
        (void)xTaskDelayUntil(&wake_time, period_ticks);
    }
}
