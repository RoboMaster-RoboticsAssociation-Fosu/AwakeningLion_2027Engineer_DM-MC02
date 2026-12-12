/**
 * @file arm_task.c
 * @brief 新机械臂固定装配及电机内部 MIT 角度闭环。
 * @note 通过统一控制命令接收目标、增益和标零；本模块不区分输入来源。
 */
#include "arm_task.h"
#include "arm_fault_system.h"
#include "arm_usb_messages.h"
#include "arm_dynamics_compensation.h"

#include "FreeRTOS.h"
#include "task.h"
#include "bsp_dwt.h"
#include "fdcan.h"
#include "led_system.h"
#include <math.h>
#include <string.h>

#define ARM_TASK_PERIOD_MS 1U
#define ARM_FEEDBACK_TIMEOUT_MS 50U
#define ARM_MANAGEMENT_PERIOD_MS 10U

/**
 * @brief 左臂传动表：修改后重新编译烧录，运行中不提供修改入口。
 * @note Pitch 上抬为正；Roll 从下一被控连杆向后看逆时针为正；Yaw 俯视逆时针为正。
 *       两台 J4340 均回报模组输出轴数据；本表仅含模组以外的传动比（Yaw 2、Roll1 1）。
 *       Yaw reversed=false 仅为待装配确认的默认值；其余未说明外部传动默认 1。
 *       Roll3 比例 2；grip 比例 1 只到丝杆驱动轴，开度映射另行标定。
 */
const ArmTransmission_t g_arm_transmission[ARM_JOINT_COUNT] = {
    [ARM_JOINT_YAW]    = {.ratio = 2.0f, .reversed = false, .control_min_rad = -2.921, .control_max_rad = 2.719},
    [ARM_JOINT_PITCH1] = {.ratio = 1.0f, .reversed = false, .control_min_rad = -0, .control_max_rad = 2.898},
    [ARM_JOINT_ROLL1]  = {.ratio = 1.0f, .reversed = false, .control_min_rad = -3.022, .control_max_rad = 2.910},
    [ARM_JOINT_PITCH2] = {.ratio = 1.0f, .reversed = true,  .control_min_rad = -0, .control_max_rad = 3.492},
    [ARM_JOINT_ROLL2]  = {.ratio = 1.0f, .reversed = false, .control_min_rad = -2.918, .control_max_rad = 3.018},
    [ARM_JOINT_PITCH3] = {.ratio = 1.0f, .reversed = true,  .control_min_rad = -2.373, .control_max_rad = 2.373},
    [ARM_JOINT_ROLL3]  = {.ratio = 2.0f, .reversed = true,  .control_min_rad = -INFINITY, .control_max_rad = INFINITY},
    [ARM_JOINT_GRIP]   = {.ratio = 1.0f, .reversed = true,  .control_min_rad = -INFINITY, .control_max_rad = INFINITY},
};

/* P/D 由既有运控链计算；公共 PID 的 P、D 分量保持零，仅输出其内部积分。 */
#define ARM_POSITION_PID_DEFAULTS \
    .mode = PID_POSITIONAL_MODE, .initialized = true, \
    .improvement_flags = PID_IMPROVEMENT_EXTERNAL_P | PID_IMPROVEMENT_EXTERNAL_D | PID_IMPROVEMENT_INTEGRAL_LIMIT

ArmTask_t g_arm_task = {
    .damiao_motor = {
        [ARM_JOINT_YAW] = DM_MOTOR_CREATE(Mit_mode, DM_J4340, 0x01U, 0x11U),
        [ARM_JOINT_PITCH1] = DM_MOTOR_CREATE(Mit_mode, DM_J10010L, 0x02U, 0x12U), //上抬往负数增大
        [ARM_JOINT_ROLL1] = DM_MOTOR_CREATE(Mit_mode, DM_J4340_V1_1, 0x03U, 0x13U), //对着电机转轴看，逆时针为正
        [ARM_JOINT_PITCH2] = DM_MOTOR_CREATE(Mit_mode, DM_J6248P_2EC, 0x04U, 0x14U), //上抬往负数增大
        [ARM_JOINT_ROLL2] = DM_MOTOR_CREATE(Mit_mode, DM_J4310_TMAX_12_5, 0x05U, 0x15U), //对着电机转轴看，逆时针为正
        [ARM_JOINT_PITCH3] = DM_MOTOR_CREATE(Mit_mode, DM_J4310_TMAX_12_5, 0x06U, 0x16U), //末端翘起为负向增大
    },
    .rs05_motor = {
        [0] = RS05_MOTOR_CREATE(RS05_MOTOR_PROTOCOL_MIT, 0x07U, 0xFDU), //对着电机转轴看，逆时针为负
        [1] = RS05_MOTOR_CREATE(RS05_MOTOR_PROTOCOL_MIT, 0x08U, 0xFDU),
    },
    /**
     * @brief 夹爪固定配置：实测闭合坐标 -3.433rad，全开坐标 -11.817rad。
     * @note 开合坐标行程为 -11.817 - (-3.433) = -8.384rad；闭合基准仍由归零建立。
     *       开度范围为 0～1；自动归零参数尚未实测，保持 0 并明确拒绝。
     *       人工点动由每次请求显式给出速度、加速度和电机侧限力矩，不写 Flash。
     */
    .gripper = {
        .travel_rad = -8.384f,
        .home_speed_rad_s = 1.0f,         /* 寻零速度，rad/s。 */
        .home_acceleration_rad_s2 = 1.0f, /* 寻零加速度，rad/s²。 */
        .grip_torque_limit_nm = 1.0f,    /* 开合坐标上的力矩差上限（夹持力），N·m；Roll3 不套用。 */
        .contact_torque_nm = 0.2f,        /* 闭合方向接触力矩阈值，N·m。 */
        .contact_speed_rad_s = 0.3f,      /* 停转速度阈值，rad/s。 */
        .contact_duration_ms = 1000U,        /* 接触条件持续时间，ms。 */
        .home_max_travel_rad = 8.384f,      /* 寻零最大行程，rad。 */
        .home_timeout_ms = 10000U,            /* 整个归零动作（寻零+回水平）的总超时，ms。 */
        .level_speed_rad_s = 1.0f,        /* Roll3 回水平速度，rad/s。 */
        .view = {.opening = NAN},
    },
    .control = {
        .motion_limit_enabled = true,
        .period_ms = {2U, 2U, 2U, 2U, 2U, 2U, 1U, 1U},
        /* 控制侧速度/加速度安全上限，单位 rad/s 和 rad/s²。
         * 普通关节安全上限应宽于本地姿态表的动作斜坡。 */
        .motion_limit = {
            [ARM_JOINT_YAW] = {.speed_rad_s = 2.0f, .acceleration_rad_s2 = 1.8f},
            [ARM_JOINT_PITCH1] = {.speed_rad_s = 2.0f, .acceleration_rad_s2 = 1.8f},
            [ARM_JOINT_ROLL1] = {.speed_rad_s = 2.0f, .acceleration_rad_s2 = 1.8f},
            [ARM_JOINT_PITCH2] = {.speed_rad_s = 2.0f, .acceleration_rad_s2 = 1.8f},
            [ARM_JOINT_ROLL2] = {.speed_rad_s = 2.0f, .acceleration_rad_s2 = 1.8f},
            [ARM_JOINT_PITCH3] = {.speed_rad_s = 2.0f, .acceleration_rad_s2 = 1.8f},
            [ARM_JOINT_ROLL3] = {.speed_rad_s = 2.0f, .acceleration_rad_s2 = 2.0f},
            [ARM_JOINT_GRIP] = {.speed_rad_s = 2.0f, .acceleration_rad_s2 = 2.0f},
        },
        /* 电机集成减速器输出轴的额定力矩，N·m。RS05 取产品页规格。 */
        .rated_motor_torque_nm = {
            [ARM_JOINT_YAW] = 9.0f,
            [ARM_JOINT_PITCH1] = 40.0f,
            [ARM_JOINT_ROLL1] = 12.0f,
            [ARM_JOINT_PITCH2] = 30.0f,
            [ARM_JOINT_ROLL2] = 3.5f,
            [ARM_JOINT_PITCH3] = 3.5f,
            [ARM_JOINT_ROLL3] = 1.6f,
            [ARM_JOINT_GRIP] = 1.6f, /* 与 Roll3 共同承担腕转积分力矩。 */
        },
        /* 电机侧 Kp、Ki、Kd，单位分别为 N·m/rad、N·m/(rad·s)、N·m·s/rad。
         * 积分限幅由额定力矩和同侧实测输出计算。 */
        .joint_pid = {
            [ARM_JOINT_YAW] = { /* J4340，额定 9 N·m */
                ARM_POSITION_PID_DEFAULTS, .kp = 32.0f, .ki = 16.0f, .kd = 1.0f,
            },
            [ARM_JOINT_PITCH1] = { /* J10010L，额定 40 N·m */
                ARM_POSITION_PID_DEFAULTS, .kp = 240.0f, .ki = 110.0f, .kd = 1.0f,
            },
            [ARM_JOINT_ROLL1] = { /* J4340 V1.1，额定 12 N·m */
                ARM_POSITION_PID_DEFAULTS, .kp = 64.0f, .ki = 32.0f, .kd = 1.0f,
            },
            [ARM_JOINT_PITCH2] = { /* J6248P-2EC，额定 30 N·m */
                ARM_POSITION_PID_DEFAULTS, .kp = 200.0f, .ki = 90.0f, .kd = 1.0f,
            },
            [ARM_JOINT_ROLL2] = { /* J4310 12.5 N·m 峰值版，额定 3.5 N·m */
                ARM_POSITION_PID_DEFAULTS, .kp = 48.0f, .ki = 24.0f, .kd = 1.0f,
            },
            [ARM_JOINT_PITCH3] = { /* J4310 12.5 N·m 峰值版，额定 3.5 N·m */
                ARM_POSITION_PID_DEFAULTS, .kp = 128.0f, .ki = 32.0f, .kd = 1.0f,
            },
            [ARM_JOINT_ROLL3] = { /* RS05，额定 1.6 N·m（产品页规格） */
                ARM_POSITION_PID_DEFAULTS, .kp = 32.0f, .ki = 16.0f, .kd = 1.0f,
            },
            [ARM_JOINT_GRIP] = { /* RS05，开合由夹爪状态机控制，不启用独立积分 */
                .kp = 32.0f, .ki = 0.0f, .kd = 1.0f,
            },
        },
    },
};

#undef ARM_POSITION_PID_DEFAULTS

/* 丢失历史圈数后等待两台新鲜反馈，共同恢复坐标，不永久屏蔽角度观测。 */
static bool g_arm_pair_rebase_pending;
static bool g_arm_gripper_feedback_hold; /* 当前联动由实测位置恢复，独立于显式 STOP 保持。 */
static bool g_arm_grip_follow_roll_feedback; /* 本控制周期夹爪按实测腕角保持相对开度。 */
/** @brief USB目标（独立电机/夹爪）的本地采样与停止状态；UART7直控不使用。 */
static struct
{
    float position[ARM_JOINT_COUNT];
    float velocity[ARM_JOINT_COUNT];
    float goal[ARM_JOINT_COUNT];
    float requested_goal[ARM_JOINT_COUNT];
    bool initialized[ARM_JOINT_COUNT];
    bool motor_debug; /* 独立电机插值与夹爪机构联动互斥；STOP保留原模式以完成制动。 */
    uint32_t time_ms;
    uint32_t request_id;
    uint32_t session;
    uint32_t trajectory_time_ms;
    float reference_position[ARM_JOINT_GRIP];
    float reference_velocity[ARM_JOINT_GRIP];
    float friction_nm[ARM_JOINT_GRIP];
    float inertia_nm[ARM_JOINT_GRIP];
    bool timed_reference;
    FaultCode_t fault_code;
    FaultCode_t first_fault;
    uint32_t first_fault_request_id;
    uint8_t target_mask;
    bool time_initialized;
    bool stopping;
    bool accepted;
    bool completed;
    bool enabled;
    bool lease_valid;
    ArmGripperSnapshot_t gripper_snapshot;
} g_arm_application;

/* 手扶的速度判定和角度目标属于 ArmTask，按关节独立停稳。 */
static struct
{
    bool active;
    bool wrist_coupled; /* 本周期使用实测 Roll3 补偿夹爪开度。 */
    uint32_t time_ms;
    struct
    {
        bool initialized;
        bool moving;
        float goal_rad;
    } joint[ARM_JOINT_COUNT];
} g_arm_hand_guiding;

/* Measured-motion history belongs to manual assistance, separate from trajectory derivatives. */
static struct
{
    bool active;
    ArmHandAssist_t joint[ARM_JOINT_GRIP];
} g_arm_manual;

/* 本地姿态表。ROS initial 对应 H7 控制坐标的七轴零位。 */
static const struct
{
    float joint_rad[ARM_JOINT_GRIP];
    float speed_rad_s;
    float acceleration_rad_s2;
} g_arm_local_poses[ARM_LOCAL_POSE_COUNT] = {
    [ARM_LOCAL_POSE_INITIAL] = {
        .joint_rad = {0.0f},
        .speed_rad_s = 0.35f,
        .acceleration_rad_s2 = 0.70f,
    },
};
static struct
{
    ArmLocalPose_e pose;
    uint32_t time_ms;
    bool running;
    bool roll_requested;
} g_arm_local_pose;
static bool g_arm_local_gripper_home; /* 本地 HOME 运行期间使用遥控许可。 */
static bool g_arm_remote_gripper; /* CH1 回中后继续保持最后选中的开度。 */
static float g_arm_applied_grip_coordinate_rad = NAN; /* 最近一次成功下发的开合坐标。 */

/* 仅记录成功发送的关节侧命令值，未发送或有故障的轴用有效位区分。 */
static struct
{
    ArmTorqueMode_e mode;
    uint8_t valid;
    float friction[ARM_JOINT_COUNT];
    float inertia[ARM_JOINT_COUNT];
    float gravity[ARM_JOINT_COUNT];
    float closed[ARM_JOINT_COUNT];
    float total[ARM_JOINT_COUNT];
} g_arm_torque;

/* 两个厂商各自保留驱动实例，不建立通用电机注册表或转发适配函数。 */
static FDCAN_HandleTypeDef *const g_arm_dm_bus[ARM_DAMIAO_MOTOR_COUNT] = {
    &hfdcan1, &hfdcan1, &hfdcan2, &hfdcan2, &hfdcan2, &hfdcan2,
};
/* 电机集成减速器输出轴的峰值上限，单位 N·m。外部传动比与 MIT 编码量程另计。 */
static const float tcp_cap[8] = {27.0f,120.0f,40.0f,97.0f,12.5f,12.5f,5.5f,5.5f};
enum { HOST_OFF, HOST_WAIT, HOST_ACTIVE };
/* ArmTask owns the physical grant, supplemental command and per-drive dispatch receipt. */
static struct {
    uint32_t epoch, session, id, source_ms;
    uint8_t phase, sent_mask, limited_mask;
    float extra_joint_nm[7], sent_joint_nm[8], base_motor_nm[8];
    float opening, opening_last;
    bool have_opening, position_pid;
} host;

/* 七轴位置积分运行在 ArmTask。夹爪开合仍由夹爪状态机管理。 */
static struct
{
    uint32_t sequence[ARM_JOINT_GRIP], time_ms[ARM_JOINT_GRIP];
    uint8_t seeded_mask;
} g_arm_position_pid;

static ArmTaskCommand_t g_arm_input;
static uint32_t g_arm_management_time_ms;
static bool g_arm_management_started;
static bool g_arm_previous_enabled;

/** @brief 任务逐轴发送节奏，首次运控不等待周期。 */
static struct
{
    bool motion_started;
    uint32_t motion_time_ms;
    uint8_t pair_send_failures; /* 联动时该轴连续发送失败次数；成功运控发送后清零。 */
} g_arm_motion_schedule[ARM_JOINT_COUNT];

/* 联动允许偶发发送失败；同一轴连续三次失败则撤销夹爪基准和动作。 */
#define ARM_PAIR_SEND_FAILURE_LIMIT 3U
/* 新样本必须在此期限内推进轨迹时间；重复 USB 帧只能保持普通通信租约。 */
#define ARM_MAX_CONTROL_GAP_MS 20U

/** @brief 区分厂商实例的握手状态，供机械臂许可和联动判断使用。 */
static bool arm_task_axis_active(uint32_t joint)
{
    return joint < ARM_DAMIAO_MOTOR_COUNT
        ? g_arm_task.damiao_motor[joint].Command.state == DM_ENABLE_ACTIVE
        : g_arm_task.rs05_motor[joint - ARM_JOINT_ROLL3].enable.state == RS05_ENABLE_ACTIVE;
}

/** @brief 单次提取输入更新；周期许可保留，动作和参数掩码在同一临界区消费。 */
static void arm_task_read_command(ArmTaskCommand_t *command)
{
    taskENTER_CRITICAL();
    *command = g_arm_input;
    g_arm_input.target_update_mask = 0U;
    g_arm_input.kp_update_mask = 0U;
    g_arm_input.kd_update_mask = 0U;
    g_arm_input.zero_request_mask = 0U;
    g_arm_input.gripper_request_update = false;
    g_arm_input.local_pose_start = false;
    g_arm_input.gripper_home_start = false;
    g_arm_input.application_request_update = false;
    taskEXIT_CRITICAL();
}

void ArmTask_Notify(const ArmTaskCommand_t *command)
{
    uint32_t joint;

    if (command == NULL)
    {
        return;
    }
    bool local_control = command->hand_guiding || command->local_pose != ARM_LOCAL_POSE_NONE;
    uint8_t targets = command->freeze_targets || local_control ? 0U : command->target_update_mask;
    uint8_t kp = command->kp_update_mask;
    uint8_t kd = command->kd_update_mask;
    for (joint = 0U; joint < ARM_JOINT_COUNT && (targets | kp | kd) != 0U; ++joint)
    {
        uint8_t bit = (uint8_t)(1U << joint);
        if ((targets & bit) != 0U && !isfinite(command->joint_target_rad[joint])) { targets &= (uint8_t)~bit; }
        if ((kp & bit) != 0U && !isfinite(command->kp[joint])) { kp &= (uint8_t)~bit; }
        if ((kd & bit) != 0U && !isfinite(command->kd[joint])) { kd &= (uint8_t)~bit; }
    }

    taskENTER_CRITICAL();
    g_arm_input.tcp_epoch = command->tcp_epoch;
    g_arm_input.host_load_id = command->host_load_id;
    g_arm_input.host_load_epoch = command->host_load_epoch;
    g_arm_input.host_load_stamp = command->host_load_stamp;
    g_arm_input.host_load_revision = command->host_load_revision;
    g_arm_input.host_opening = command->host_opening;
    memcpy(g_arm_input.host_load_nm, command->host_load_nm, sizeof(g_arm_input.host_load_nm));
    g_arm_input.enabled = command->enabled;
    g_arm_input.freeze_targets = command->freeze_targets;
    g_arm_input.hand_guiding = command->hand_guiding;
    g_arm_input.local_pose_start = command->enabled && !command->freeze_targets &&
        command->local_pose != ARM_LOCAL_POSE_NONE &&
        (command->local_pose_start ||
         (g_arm_input.local_pose == command->local_pose && g_arm_input.local_pose_start));
    g_arm_input.local_pose = command->local_pose;
    g_arm_input.gripper_home_start = command->enabled && !command->freeze_targets &&
        (g_arm_input.gripper_home_start || command->gripper_home_start);
    g_arm_input.gripper_stick = command->enabled && !command->freeze_targets
        ? command->gripper_stick : 0.0f;
    g_arm_input.gripper_lease_valid = command->gripper_lease_valid;
    g_arm_input.application_control = command->application_control;
    g_arm_input.application_session = command->application_session;
    g_arm_input.application_lease_valid = command->application_lease_valid;
    if (command->application_request_update)
    {
        g_arm_input.application_request_update = true;
        g_arm_input.application_request_id = command->application_request_id;
        g_arm_input.application_stop = command->application_stop;
        g_arm_input.application_motor_debug = command->application_motor_debug;
        g_arm_input.torque_mode_update = command->torque_mode_update;
        g_arm_input.torque_mode = command->torque_mode;
        g_arm_input.application_timed_reference = command->application_timed_reference;
        g_arm_input.application_trajectory_time_ms = command->application_trajectory_time_ms;
        if (command->application_timed_reference)
        {
            memcpy(g_arm_input.application_velocity_rad_s, command->application_velocity_rad_s,
                   sizeof(g_arm_input.application_velocity_rad_s));
        }
    }
    if (command->gripper_request_update)
    {
        g_arm_input.gripper_request = command->gripper_request;
        g_arm_input.gripper_request_update = true;
    }
    if (local_control)
    {
        /* 本地手臂模式接管时丢弃尚未消费的上位机目标。 */
        g_arm_input.application_request_update = false;
        g_arm_input.gripper_request_update = false;
    }
    if (command->freeze_targets || local_control)
    {
        g_arm_input.target_update_mask = 0U;
    }
    for (joint = 0U; joint < ARM_JOINT_COUNT && (targets | kp | kd) != 0U; ++joint)
    {
        uint8_t bit = (uint8_t)(1U << joint);
        if ((targets & bit) != 0U)
        {
            g_arm_input.joint_target_rad[joint] = command->joint_target_rad[joint];
            g_arm_input.target_update_mask |= bit;
            targets &= (uint8_t)~bit;
        }
        if ((kp & bit) != 0U)
        {
            g_arm_input.kp[joint] = command->kp[joint];
            g_arm_input.kp_update_mask |= bit;
            kp &= (uint8_t)~bit;
        }
        if ((kd & bit) != 0U)
        {
            g_arm_input.kd[joint] = command->kd[joint];
            g_arm_input.kd_update_mask |= bit;
            kd &= (uint8_t)~bit;
        }
    }
    g_arm_input.zero_request_mask |= command->zero_request_mask;
    taskEXIT_CRITICAL();
}

static ArmTaskSnapshot_t g_arm_snapshots[2];
static uint8_t g_arm_published_index;
static bool g_arm_motor_fault_reported;

#if defined(__ARM_ARCH_7EM__)
/* First successful TX for each source sample. Hardware TXBTO confirms bus transmission;
 * the 1 ms task observation is an upper bound. Reused or cancelled slots produce no data. */
static struct {
    uint32_t epoch;
    struct { uint32_t slot, source, seen_source, completed_source, done; bool seen, valid; } axis[8];
} g_wired_tx;

static FDCAN_HandleTypeDef *arm_task_axis_bus(unsigned axis)
{
    return axis < ARM_DAMIAO_MOTOR_COUNT ? g_arm_dm_bus[axis] : &hfdcan2;
}

static void arm_task_note_tx(unsigned axis)
{
    FDCAN_HandleTypeDef *bus = arm_task_axis_bus(axis);
    uint32_t slot = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(bus);
    if (g_wired_tx.epoch != host.epoch) {
        memset(&g_wired_tx, 0, sizeof(g_wired_tx));
        g_wired_tx.epoch = host.epoch;
    }
    /* Another accepted frame in this FIFO slot invalidates the previous unobserved completion. */
    for (unsigned i = 0; i < 8U; ++i) {
        if (g_wired_tx.axis[i].slot == slot && arm_task_axis_bus(i) == bus) g_wired_tx.axis[i].slot = 0;
    }
    if (!g_wired_tx.axis[axis].seen || g_wired_tx.axis[axis].seen_source != host.source_ms) {
        g_wired_tx.axis[axis].slot = slot;
        g_wired_tx.axis[axis].seen = true;
        g_wired_tx.axis[axis].source = g_wired_tx.axis[axis].seen_source = host.source_ms;
    }
}
#endif

/** @brief Publish one complete control cycle for lower-priority telemetry consumers. */
static void arm_task_publish_snapshot(uint32_t sampled_at_ms, uint32_t motor_clock_ms)
{
    uint8_t next = (uint8_t)(g_arm_published_index ^ 1U);
    ArmTaskSnapshot_t *snapshot = &g_arm_snapshots[next];
    uint32_t joint;

    for (joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        snapshot->tx_source_age_ms[joint] = snapshot->tx_completion_ms[joint] = UINT8_MAX;
#if defined(__ARM_ARCH_7EM__)
        if (host.phase == HOST_ACTIVE && g_wired_tx.epoch == host.epoch) {
            uint32_t slot = g_wired_tx.axis[joint].slot;
            FDCAN_GlobalTypeDef *bus = arm_task_axis_bus(joint)->Instance;
            if (slot && !(bus->TXBRP & slot)) {
                if ((bus->TXBTO & slot) && !(bus->TXBCF & slot)) {
                    g_wired_tx.axis[joint].done = HAL_GetTick();
                    g_wired_tx.axis[joint].completed_source = g_wired_tx.axis[joint].source;
                    g_wired_tx.axis[joint].valid = true;
                }
                g_wired_tx.axis[joint].slot = 0;
            }
            uint32_t age = sampled_at_ms - g_wired_tx.axis[joint].completed_source;
            uint32_t lag = g_wired_tx.axis[joint].done - g_wired_tx.axis[joint].completed_source;
            if (g_wired_tx.axis[joint].valid && age < UINT8_MAX && lag < UINT8_MAX) {
                snapshot->tx_source_age_ms[joint] = (uint8_t)age;
                snapshot->tx_completion_ms[joint] = (uint8_t)lag;
            }
        }
#endif
        snapshot->joint_feedback[joint] = g_arm_task.joint_feedback[joint];
        snapshot->motor_feedback[joint] = g_arm_task.motor_feedback[joint];
        snapshot->motor_link_state[joint] = g_arm_task.motor_link_state[joint];
        snapshot->applied_target_rad[joint] = g_arm_task.control.applied_target_rad[joint];
        snapshot->friction_torque_nm[joint] = g_arm_torque.friction[joint];
        snapshot->inertia_torque_nm[joint] = g_arm_torque.inertia[joint];
        snapshot->gravity_torque_nm[joint] = g_arm_torque.gravity[joint];
        snapshot->closed_loop_torque_nm[joint] = g_arm_torque.closed[joint];
        snapshot->output_torque_nm[joint] = g_arm_torque.total[joint];
    }
    snapshot->torque_valid_mask = g_arm_application.enabled ? g_arm_torque.valid : 0U;
    snapshot->tcp_trip = (ArmMotionTrip_t){0};
    snapshot->tcp_epoch = host.epoch;
    snapshot->tcp_id = host.id;
    snapshot->tcp_revision = host.position_pid ? ARM_USB_HOST_LOAD_POSITION_PID : 0U;
    snapshot->tcp_flags[0] = host.phase;
    snapshot->tcp_flags[1] = 0U;
    snapshot->tcp_flags[2] = 0U;
    snapshot->host_load_receipt = host.phase == HOST_ACTIVE ? host.id : 0U;
    snapshot->host_load_limited = host.limited_mask;
    for (unsigned i = 0; i < 8; ++i)
    {
        const ArmTransmission_t *t = &g_arm_transmission[i];
        snapshot->tcp_sent[i] = g_arm_torque.total[i] / (t->reversed ? -t->ratio : t->ratio);
        snapshot->tcp_cap[i] = tcp_cap[i];
        snapshot->host_load_base_motor[i] = host.base_motor_nm[i];
        if (i < 7U) { snapshot->host_load_applied[i] = host.sent_joint_nm[i]; }
    }
    snapshot->host_load_applied[ARM_JOINT_ROLL3] += host.sent_joint_nm[ARM_JOINT_GRIP];
    snapshot->torque_mode = g_arm_torque.mode;
    snapshot->gripper = g_arm_application.gripper_snapshot;
    snapshot->applied_grip_coordinate_rad = g_arm_applied_grip_coordinate_rad;
    snapshot->application_session = g_arm_application.session;
    snapshot->application_timed_reference = g_arm_application.timed_reference;
    snapshot->application_request_id = g_arm_application.request_id;
    snapshot->application_fault = g_arm_application.first_fault;
    snapshot->application_fault_request_id = g_arm_application.first_fault_request_id;
    snapshot->enabled = g_arm_application.enabled;
    snapshot->application_lease_valid = g_arm_application.lease_valid;
    snapshot->application_accepted = g_arm_application.accepted;
    snapshot->application_completed = g_arm_application.completed;
    for (joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        snapshot->motor_error[joint] = g_arm_task.motor_error[joint];
        if (snapshot->motor_error[joint] != FAULT_NONE)
        { snapshot->torque_valid_mask &= (uint8_t)~(1U << joint); }
    }
    snapshot->tcp_flags[3] = host.epoch ? snapshot->torque_valid_mask : 0U;
    snapshot->host_load_valid = snapshot->host_load_receipt ? host.sent_mask & snapshot->torque_valid_mask : 0U;
#if defined(__ARM_ARCH_7EM__)
    for (unsigned i = 0; i < 8; ++i)
    {
        if (!g_wired_tx.axis[i].valid || g_wired_tx.axis[i].completed_source != host.source_ms)
        { snapshot->host_load_valid &= (uint8_t)~(1U << i); }
    }
#endif
    snapshot->sample_time_ms = sampled_at_ms;
    snapshot->motor_clock_ms = motor_clock_ms;
    taskENTER_CRITICAL();
    g_arm_published_index = next;
    taskEXIT_CRITICAL();
}

void ArmTask_ReadSnapshot(ArmTaskSnapshot_t *snapshot)
{
    if (snapshot == NULL) { return; }
    taskENTER_CRITICAL();
    *snapshot = g_arm_snapshots[g_arm_published_index];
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
    /* CAN1 仅 Yaw/Pitch1；CAN2 同时接收四台 DM 和两台 RS05，CAN3 不接电机。 */
    if (hcan == &hfdcan2)
    {
        for (index = 0U; index < ARM_RS05_MOTOR_COUNT; index++)
        {
            (void)RS05_Motor_OnRx(&g_arm_task.rs05_motor[index], header, data,
                                  data_length, DWT_GetTimeMs());
        }
    }
    if ((hcan != &hfdcan1) && (hcan != &hfdcan2))
    {
        return;
    }
    first = hcan == &hfdcan1 ? 0U : 2U;
    for (index = first; index < (hcan == &hfdcan1 ? 2U : ARM_DAMIAO_MOTOR_COUNT); index++)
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

/** @brief 丢弃未知历史圈数，保留闭合基准并恢复两台RS05的一致坐标分支。
 * @note 只在两台反馈均新鲜时提交；正常连续反馈不经过本路径。
 *       固定传动下，Roll3控制角回绕周期4pi、夹爪8pi；已知开合行程8.6rad
 *       小于4pi，可从闭合/全开区间选择唯一分支。基准未建立时只重建驱动角。
 *       区间无法唯一确定时保留原始观测，等待有效相对坐标，不猜开度或移动基准。
 */
static bool arm_task_rebase_rs05_pair(const RS05_Motor_FeedbackState_t pair[ARM_RS05_MOTOR_COUNT])
{
    const float period = 25.1327412287f;
    const ArmJointFeedback_t *roll = &g_arm_task.motor_feedback[ARM_JOINT_ROLL3];
    const ArmJointFeedback_t *grip = &g_arm_task.motor_feedback[ARM_JOINT_GRIP];
    const ArmTransmission_t *roll_transmission = &g_arm_transmission[ARM_JOINT_ROLL3];
    const ArmTransmission_t *grip_transmission = &g_arm_transmission[ARM_JOINT_GRIP];
    float roll_scale = roll_transmission->reversed ? -roll_transmission->ratio : roll_transmission->ratio;
    float grip_scale = grip_transmission->reversed ? -grip_transmission->ratio : grip_transmission->ratio;
    float roll_motor = roll->angle_rad;
    uint32_t joint;
    if (!roll->valid || !grip->valid || roll->fault || grip->fault ||
        !isfinite(roll_motor) || !isfinite(grip->angle_rad) ||
        !isfinite(roll_scale) || !isfinite(grip_scale) || roll_scale == 0.0f || grip_scale == 0.0f)
    {
        return false;
    }
    if (g_arm_task.gripper.view.homed)
    {
        float closed = g_arm_task.gripper.view.closed_coordinate_rad;
        float travel = g_arm_task.gripper.travel_rad;
        float step = -period / roll_scale;
        float coordinate = grip->angle_rad / grip_scale - roll_motor / roll_scale;
        /* 由两轴反馈量化步长留容差；不把协议端点跨度25.14当成实际回绕周期。 */
        float tolerance = 4.0f * (2.0f * RS05_MOTOR_POSITION_MAX) / 65535.0f *
            (1.0f / fabsf(roll_scale) + 1.0f / fabsf(grip_scale));
        float low = fminf(closed, closed + travel);
        float high = fmaxf(closed, closed + travel);
        float turns;
        if (!isfinite(closed) || !isfinite(travel) || fabsf(travel) <= 0.0f ||
            high - low + 2.0f * tolerance >= fabsf(step))
        {
            return false;
        }
        turns = roundf(((low + high) * 0.5f - coordinate) / step);
        coordinate += turns * step;
        if (coordinate < low - tolerance || coordinate > high + tolerance) { return false; }
        roll_motor += turns * period;
    }
    for (joint = ARM_JOINT_ROLL3; joint < ARM_JOINT_COUNT; ++joint)
    {
        float motor = joint == ARM_JOINT_ROLL3 ? roll_motor : grip->angle_rad;
        float scale = joint == ARM_JOINT_ROLL3 ? roll_scale : grip_scale;
        RS05_Motor_Info_t *rs05 = &g_arm_task.rs05_motor[joint - ARM_JOINT_ROLL3];
        RS05_Motor_RebaseContinuousFromFeedback(&rs05->continuous, &pair[joint - ARM_JOINT_ROLL3], motor);
        rs05->enable.state = RS05_ENABLE_DISABLED;
        g_arm_motion_schedule[joint].motion_started = false;
        g_arm_task.joint_feedback[joint].angle_rad = motor;
        g_arm_task.control.joint_target_rad[joint] = motor / scale;
        g_arm_task.control.applied_target_rad[joint] = motor / scale;
    }
    return true;
}

/** @brief 在同一临界区提取本周期运动反馈，不持锁发送 CAN。 */
static uint32_t arm_task_feedback_sample_ms;

static uint32_t arm_task_snapshot_feedback(void)
{
    uint32_t index;
    uint32_t now_ms;
    bool rebase_requested = false;

    RS05_Motor_FeedbackState_t pair[ARM_RS05_MOTOR_COUNT];

    taskENTER_CRITICAL();
    /* Synchronize the clock with both ISR producers' raw feedback. */
    now_ms = DWT_GetTimeMs();
    arm_task_feedback_sample_ms = HAL_GetTick();
    for (index = 0U; index < ARM_DAMIAO_MOTOR_COUNT; ++index)
    {
        const DM_Motor_Info_t *motor = &g_arm_task.damiao_motor[index];
        g_arm_task.joint_feedback[index] = (ArmJointFeedback_t){
            .angle_rad = motor->Data.pos, .velocity_rad_s = motor->Data.vel,
            .torque_nm = motor->Data.tor, .received_time_ms = motor->last_feedback_time_ms,
            .sequence = motor->feedback_sequence, .state = (uint8_t)motor->Data.state,
            .valid = motor->feedback_valid,
        };
    }
    for (index = 0U; index < ARM_RS05_MOTOR_COUNT; ++index)
    {
        pair[index] = g_arm_task.rs05_motor[index].feedback;
    }
    taskEXIT_CRITICAL();

    for (index = 0U; index < ARM_DAMIAO_MOTOR_COUNT; ++index)
    {
        ArmJointFeedback_t *feedback = &g_arm_task.joint_feedback[index];
        feedback->valid = feedback->valid &&
            (uint32_t)(now_ms - feedback->received_time_ms) <= ARM_FEEDBACK_TIMEOUT_MS;
        feedback->fault = feedback->valid && feedback->state != DM_MOTOR_STATE_DISABLED &&
            feedback->state != DM_MOTOR_STATE_ENABLED;
    }
    for (index = 0U; index < ARM_RS05_MOTOR_COUNT; ++index)
    {
        RS05_Motor_ContinuousPosition_t *continuous = &g_arm_task.rs05_motor[index].continuous;
        RS05_Motor_FeedbackState_t *sample = &pair[index];
        ArmJointFeedback_t *feedback = &g_arm_task.joint_feedback[ARM_JOINT_ROLL3 + index];
        sample->valid = sample->valid &&
            (uint32_t)(now_ms - sample->last_update_ms) <= ARM_FEEDBACK_TIMEOUT_MS;
        *feedback = (ArmJointFeedback_t){
            .angle_rad = sample->data.position_rad, .velocity_rad_s = sample->data.velocity_rad_s,
            .torque_nm = sample->data.torque_nm, .received_time_ms = sample->last_update_ms,
            .sequence = sample->sequence, .state = sample->data.state, .valid = sample->valid,
            .fault = sample->valid && sample->data.fault,
        };
        g_arm_task.motor_feedback[ARM_JOINT_ROLL3 + index] = *feedback;
        if (feedback->valid)
        {
            /* Only this assembly uses the 8pi continuous coordinate and pair recovery. */
            if (RS05_Motor_UpdateContinuousFromFeedback(continuous, sample))
            {
                if (!continuous->initialized) { feedback->valid = false; feedback->fault = true; }
                rebase_requested = true;
            }
            if (feedback->valid && continuous->initialized) { feedback->angle_rad = continuous->continuous_rad; }
        }
    }
    if (rebase_requested && !g_arm_pair_rebase_pending)
    {
        bool involved = g_arm_task.gripper.view.active || (g_arm_application.target_mask & 0xC0U) != 0U;
        /* 只取消涉及这两轴的旧请求；不阻断其他独立轴后续的新请求。 */
        ArmGripper_CancelMotion(&g_arm_task.gripper, FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_RUN, FAULT_OBJECT_COUPLED_PAIR, FAULT_CHECK_FEEDBACK, FAULT_CONDITION_MISSING));
        if (involved)
        {
            g_arm_application.accepted = false;
            g_arm_application.stopping = true;
            g_arm_application.fault_code = FaultCode_Make(FAULT_MODULE_ARM, FAULT_PHASE_RUN, FAULT_OBJECT_COUPLED_PAIR, FAULT_CHECK_FEEDBACK, FAULT_CONDITION_MISSING);
        }
        for (index = ARM_JOINT_ROLL3; index < ARM_JOINT_COUNT; ++index)
        {
            g_arm_task.rs05_motor[index - ARM_JOINT_ROLL3].enable.state = RS05_ENABLE_DISABLED;
            g_arm_motion_schedule[index].motion_started = false;
        }
        g_arm_pair_rebase_pending = true;
    }
    /* 观测不永久锁存；保留闭合基准，不发送驱动标零。 */
    if (g_arm_pair_rebase_pending && arm_task_rebase_rs05_pair(pair))
    {
        g_arm_pair_rebase_pending = false;
    }
    /* 原始反馈与转换后反馈来自同一快照；转矩按理想传动换算，不冒充外部负载。
     * grip 仍为独立驱动坐标；Roll3/夹爪耦合的完整广义力不由这里的标量换算给出。
     */
    for (index = 0U; index < ARM_JOINT_COUNT; ++index)
    {
        ArmJointFeedback_t *feedback = &g_arm_task.joint_feedback[index];
        const ArmTransmission_t *transmission = &g_arm_transmission[index];
        float scale = transmission->reversed ? -transmission->ratio : transmission->ratio;
        if (index < ARM_DAMIAO_MOTOR_COUNT)
        {
            g_arm_task.motor_feedback[index] = *feedback;
        }
        if (!isfinite(scale) || (transmission->ratio <= 0.0f))
        {
            feedback->valid = false;
            feedback->fault = true;
            continue;
        }
        feedback->angle_rad /= scale;
        feedback->velocity_rad_s /= scale;
        feedback->torque_nm *= scale;
    }
    return now_ms;
}

/* BEGIN 电机未装齐阶段的独立调试策略。
 * 原因：各轴分开采购/调试，缺失或异常轴不能阻断已连接轴。
 * 范围：反馈诊断、逐轴使能确认和 MIT 发送；仅遥控失能统一发送失能命令。
 * 移除条件：整机装配完成，并确认恢复整臂联动保护的正式控制策略。
 */

/** @brief 更新单轴链路状态并返回诊断结果，不改动其他轴或发出停机命令。 */
static FaultCode_t arm_task_feedback_status(uint32_t joint, uint32_t now_ms)
{
    const ArmJointFeedback_t *feedback = &g_arm_task.joint_feedback[joint];
    uint8_t running_state = joint < ARM_DAMIAO_MOTOR_COUNT ? 1U : 2U;

    if (!feedback->valid ||
        ((uint32_t)(now_ms - feedback->received_time_ms) > ARM_FEEDBACK_TIMEOUT_MS))
    {
        g_arm_task.motor_link_state[joint] = feedback->sequence == 0U
            ? ARM_MOTOR_LINK_UNKNOWN : ARM_MOTOR_LINK_OFFLINE;
        return FaultCode_Make(FAULT_MODULE_MOTOR, FAULT_PHASE_RUN, (uint8_t)joint, FAULT_CHECK_FEEDBACK, FAULT_CONDITION_TIMEOUT);
    }
    if (feedback->fault || !isfinite(feedback->angle_rad) ||
        !isfinite(feedback->velocity_rad_s) || !isfinite(feedback->torque_nm))
    {
        g_arm_task.motor_link_state[joint] = ARM_MOTOR_LINK_ERROR;
        return feedback->fault
            ? FaultCode_Make(FAULT_MODULE_MOTOR, FAULT_PHASE_RUN, (uint8_t)joint, FAULT_CHECK_DRIVE_STATE, FAULT_CONDITION_FAILED)
            : FaultCode_Make(FAULT_MODULE_MOTOR, FAULT_PHASE_RUN, (uint8_t)joint, FAULT_CHECK_FEEDBACK, FAULT_CONDITION_INVALID);
    }
    g_arm_task.motor_link_state[joint] = feedback->state == running_state
        ? ARM_MOTOR_LINK_ENABLED
        : (feedback->state == 0U ? ARM_MOTOR_LINK_DISABLED : ARM_MOTOR_LINK_ONLINE);
    return FAULT_NONE;
}

/**
 * @brief 在H7换算后的控制侧坐标限幅，RS05累计角不投影到原始反馈周期。
 * @note 已越界时只允许保持当前位置或向区间内恢复，不产生额外回位动作。
 *       非法配置/数值不写 target；无限端点明确表示该端尚未配置。
 */
static bool arm_task_limit_control_target(const ArmTransmission_t *transmission,
                                         float control_angle, float *target)
{
    float low = transmission->control_min_rad;
    float high = transmission->control_max_rad;
    if (isnan(low) || isnan(high) || low > high || low == INFINITY || high == -INFINITY ||
        !isfinite(control_angle) || !isfinite(*target))
    {
        return false;
    }
    if (low == -INFINITY && high == INFINITY) { return true; }
    /* 越界后的恢复不把目标跳到远处边界，仍遵守调用者的步进/速度。 */
    low = fminf(low, control_angle);
    high = fmaxf(high, control_angle);
    *target = fminf(fmaxf(*target, low), high);
    return true;
}

/** @brief 定时轨迹接续 H7 保存的开合坐标；联动未建立时从同周期两轴反馈起步。 */
static float arm_task_timed_grip_coordinate(void)
{
    const ArmGripper_t *gripper = &g_arm_task.gripper;
    if (gripper->view.active) { return gripper->coordinate_target_rad; }
    return g_arm_task.joint_feedback[ARM_JOINT_GRIP].angle_rad -
        g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad;
}

/**
 * @brief 在写入任何轴之前校验完整轨迹点，沿用关节位置与本地速度/加速度约束。
 * @note 首帧接续 H7 已下发的保持目标，夹持接触可以产生静态角差。ROS 用实测反馈检查路径与到位。
 */
static FaultCode_t arm_task_check_timed_reference(const ArmTaskCommand_t *input)
{
    uint32_t time = input->application_trajectory_time_ms;
    bool continuing = g_arm_application.timed_reference;
    const ArmJointFeedback_t *grip = &g_arm_task.joint_feedback[ARM_JOINT_GRIP];
    const ArmJointFeedback_t *roll = &g_arm_task.joint_feedback[ARM_JOINT_ROLL3];
    uint32_t advance = time - g_arm_application.trajectory_time_ms;
    float dt = (float)advance * 0.001f;
    float coordinate = arm_task_timed_grip_coordinate();
    float drive = input->joint_target_rad[ARM_JOINT_ROLL3] + coordinate;
    float limited_drive = drive;

    uint8_t phase = continuing ? FAULT_PHASE_RUN : FAULT_PHASE_START;
    if (input->target_update_mask != 0x7FU)
    { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, FAULT_OBJECT_ALL, FAULT_CHECK_MASK, FAULT_CONDITION_INVALID); }
    /* Pi owns stream continuity. Ordered time is required only for kinematic dt. */
    if (continuing ? time <= g_arm_application.trajectory_time_ms : time != 0U)
    { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, FAULT_OBJECT_ALL, FAULT_CHECK_PERIOD, FAULT_CONDITION_INVALID); }
    if (!continuing && !g_arm_application.completed)
    { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, FAULT_OBJECT_ALL, FAULT_CHECK_CONTROL, FAULT_CONDITION_NOT_READY); }
    if (!g_arm_task.gripper.view.homed)
    { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, FAULT_OBJECT_GRIP, FAULT_CHECK_CALIBRATION, FAULT_CONDITION_MISSING); }
    if (!grip->valid || grip->fault || grip->state != 2U || roll->state != 2U ||
        !arm_task_axis_active(ARM_JOINT_GRIP) || g_arm_pair_rebase_pending ||
        (!continuing && !g_arm_motion_schedule[ARM_JOINT_GRIP].motion_started))
    { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, FAULT_OBJECT_COUPLED_PAIR, FAULT_CHECK_FEEDBACK, FAULT_CONDITION_MISSING); }
    if (!arm_task_limit_control_target(&g_arm_transmission[ARM_JOINT_GRIP], grip->angle_rad, &limited_drive))
    { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, FAULT_OBJECT_GRIP, FAULT_CHECK_POSITION, FAULT_CONDITION_INVALID); }
    if (fabsf(limited_drive - drive) > 0.00001f)
    { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, FAULT_OBJECT_GRIP,
                            FAULT_CHECK_POSITION, drive < limited_drive ? FAULT_CONDITION_BELOW : FAULT_CONDITION_ABOVE); }
    for (uint32_t joint = 0U; joint < ARM_JOINT_GRIP; ++joint)
    {
        const ArmJointFeedback_t *feedback = &g_arm_task.joint_feedback[joint];
        float q = input->joint_target_rad[joint];
        float dq = input->application_velocity_rad_s[joint];
        float speed = g_arm_task.control.motion_limit[joint].speed_rad_s;
        float acceleration = g_arm_task.control.motion_limit[joint].acceleration_rad_s2;
        float limited = q;
        uint8_t axis = (uint8_t)joint;
        if (!feedback->valid || feedback->fault || !arm_task_axis_active(joint))
        { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, axis, FAULT_CHECK_FEEDBACK, FAULT_CONDITION_MISSING); }
        if (!isfinite(speed) || speed <= 0.0f || !isfinite(acceleration) || acceleration <= 0.0f)
        { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, axis, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID); }
        if (joint == ARM_JOINT_ROLL3)
        {
            float grip_speed = g_arm_task.control.motion_limit[ARM_JOINT_GRIP].speed_rad_s;
            float grip_acceleration = g_arm_task.control.motion_limit[ARM_JOINT_GRIP].acceleration_rad_s2;
            if (!isfinite(grip_speed) || grip_speed <= 0.0f || !isfinite(grip_acceleration) || grip_acceleration <= 0.0f)
            { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, FAULT_OBJECT_GRIP, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID); }
            speed = fminf(speed, grip_speed);
            acceleration = fminf(acceleration, grip_acceleration);
        }
        if (!isfinite(dq)) { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, axis, FAULT_CHECK_VELOCITY, FAULT_CONDITION_INVALID); }
        if (fabsf(dq) > speed) { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, axis, FAULT_CHECK_VELOCITY, FAULT_CONDITION_ABOVE); }
        if (!arm_task_limit_control_target(&g_arm_transmission[joint], feedback->angle_rad, &limited))
        { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, axis, FAULT_CHECK_POSITION, FAULT_CONDITION_INVALID); }
        if (fabsf(limited - q) > 0.00001f)
        { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, axis, FAULT_CHECK_POSITION,
                                q < limited ? FAULT_CONDITION_BELOW : FAULT_CONDITION_ABOVE); }
        if (!continuing)
        {
            float held = g_arm_task.control.applied_target_rad[joint];
            /* Pitch1 零点位于两码之间，ROS 可将零下半码投影到机械下限。 */
            if (joint == ARM_JOINT_PITCH1 && held < 0.0f && held >= -0.000192f) { held = 0.0f; }
            if (!g_arm_motion_schedule[joint].motion_started || !isfinite(held) || fabsf(q - held) > 0.00001f)
            { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, axis, FAULT_CHECK_CONTROL, FAULT_CONDITION_MISMATCH); }
        }
        if (continuing && fabsf(q - g_arm_application.reference_position[joint]) > speed * dt + 0.004f)
        { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, axis, FAULT_CHECK_FOLLOW_STEP, FAULT_CONDITION_ABOVE); }
        if (continuing && fabsf(dq - g_arm_application.reference_velocity[joint]) > acceleration * dt + 0.035f)
        { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, axis, FAULT_CHECK_ACCELERATION, FAULT_CONDITION_ABOVE); }
        if (!continuing && dq != 0.0f)
        { return FaultCode_Make(FAULT_MODULE_TRAJECTORY, phase, axis, FAULT_CHECK_VELOCITY, FAULT_CONDITION_ABOVE); }
    }
    return FAULT_NONE;
}

/* 同一周期 Roll3 的控制侧力矩，供 grip 计算开合坐标上的力矩差；每轮发帧前失效。 */
static float g_arm_opposing_roll_torque_nm;
static bool g_arm_opposing_roll_valid;

/**
 * @brief Compute bounded joint-side feedforward from the arm geometry and measured angles.
 * @note The model was fitted at 50% opening and uses measured arm angles only.
 *       Revoke feedforward on stale feedback, lost permission or zeroing.
 */
static void arm_task_gravity_feedforward(const ArmTaskCommand_t *input, uint32_t now_ms,
                                         float elapsed_s, bool recovering,
                                         float joint_torque_nm[ARM_GRAVITY_FITTED_AXES])
{
    static float limit_nm[ARM_GRAVITY_FITTED_AXES];
    static bool limits_ready;
    const float ramp_duration_s = 0.250f;
    static float gain;
    float angles[ARM_GRAVITY_FITTED_AXES];
    uint32_t joint;

    /* 断联冻结运动目标，但已使能的健康关节仍通过位置环和重补承重。 */
    const bool support_requested = input->tcp_epoch || input->freeze_targets || input->hand_guiding ||
        g_arm_local_pose.pose != ARM_LOCAL_POSE_NONE ||
        (input->application_control && input->application_lease_valid);
    if (!support_requested || !input->enabled || input->zero_request_mask != 0U || recovering)
    {
        gain = 0.0f;
        return;
    }
    for (joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        if (arm_task_feedback_status(joint, now_ms) != FAULT_NONE || !arm_task_axis_active(joint))
        {
            gain = 0.0f;
            return;
        }
        if (joint < ARM_GRAVITY_FITTED_AXES) { angles[joint] = g_arm_task.joint_feedback[joint].angle_rad; }
    }
    /* The fixed model only needs its all-angle envelope once per startup. */
    if (!limits_ready) { limits_ready = ArmGravityCompensation_CalculateFittedLimits(limit_nm); }
    angles[ARM_JOINT_ROLL3] = remainderf(angles[ARM_JOINT_ROLL3], 6.283185307f);
    if (!limits_ready || !ArmGravityCompensation_CalculateFitted(angles, joint_torque_nm))
    {
        gain = 0.0f;
        return;
    }
    /* Ramp to the full model output over 250 ms, subject to the joint torque limits. */
    gain = fminf(1.0f, gain + elapsed_s / ramp_duration_s);
    for (joint = 0U; joint < ARM_GRAVITY_FITTED_AXES; ++joint)
    {
        float limit = limit_nm[joint];
        joint_torque_nm[joint] = gain * fminf(limit, fmaxf(-limit, joint_torque_nm[joint]));
    }
}

enum { ARM_SOURCE_PD = 1U, ARM_SOURCE_GRAVITY = 2U, ARM_SOURCE_FRICTION = 4U, ARM_SOURCE_INERTIA = 8U };

/** @brief Resolve the legacy wire commands and all sixteen explicit source combinations. */
static unsigned int arm_task_torque_sources(ArmTorqueMode_e mode)
{
    if (mode == ARM_TORQUE_COMBINED) { return 15U; }
    if (mode == ARM_TORQUE_CLOSED_LOOP) { return ARM_SOURCE_PD; }
    if (mode == ARM_TORQUE_GRAVITY_ONLY) { return ARM_SOURCE_GRAVITY; }
    return (unsigned int)mode & 15U;
}

/** @brief Update hand-guiding terms once per fresh encoder window, before either wrist drive sends. */
static void arm_task_update_hand_assist(bool active, uint32_t now_ms)
{
    if (active && !g_arm_manual.active) { memset(g_arm_manual.joint, 0, sizeof(g_arm_manual.joint)); }
    g_arm_manual.active = active;
    if (!active) { return; }
    for (uint32_t joint = 0U; joint < ARM_JOINT_GRIP; ++joint)
    {
        const ArmJointFeedback_t *feedback = &g_arm_task.joint_feedback[joint];
        const ArmTransmission_t *limits = &g_arm_transmission[joint];
        bool ready = arm_task_feedback_status(joint, now_ms) == FAULT_NONE && arm_task_axis_active(joint) &&
                     (uint32_t)(now_ms - feedback->received_time_ms) <= ARM_MAX_CONTROL_GAP_MS;
        if (joint == ARM_JOINT_ROLL3)
        {
            /* Homing detects finger contact from the differential wrist effort. */
            ready = ready && !g_arm_task.gripper.home_sequence &&
                    arm_task_feedback_status(ARM_JOINT_GRIP, now_ms) == FAULT_NONE &&
                    arm_task_axis_active(ARM_JOINT_GRIP) &&
                    (uint32_t)(now_ms - g_arm_task.joint_feedback[ARM_JOINT_GRIP].received_time_ms) <= ARM_MAX_CONTROL_GAP_MS;
        }
        if (ready)
        {
            ArmDynamics_UpdateHandAssist(&g_arm_manual.joint[joint], joint, feedback->received_time_ms,
                feedback->angle_rad, feedback->velocity_rad_s, limits->control_min_rad, limits->control_max_rad);
        }
        else { g_arm_manual.joint[joint] = (ArmHandAssist_t){0}; }
    }
}

/**
 * @brief 单轴有限值校验 → 驱动限幅/发送 → 成功回写；失败不覆盖已下发记录。
 * @note DM 保留电机内部 MIT PD；RS05 使用 H7 连续位置 PD，发送限幅力矩。
 *       Kp/Kd 均保持原电机侧含义，传动比不重复缩放增益。
 */
static FaultCode_t arm_task_send_motion(uint32_t joint, bool freeze_targets, float gravity_joint_nm)
{
    /* 首帧尚未成功时使用本次使能对齐的反馈角，不能冻结到上次会话的旧目标。 */
    float target = (freeze_targets && g_arm_motion_schedule[joint].motion_started)
        ? g_arm_task.control.applied_target_rad[joint] : g_arm_task.control.joint_target_rad[joint];
    float velocity = g_arm_application.timed_reference && !freeze_targets
        ? g_arm_application.reference_velocity[joint == ARM_JOINT_GRIP ? ARM_JOINT_ROLL3 : joint] : 0.0f;
    bool hand_wrist = g_arm_hand_guiding.wrist_coupled && g_arm_task.gripper.view.active &&
        !freeze_targets;
    bool grip_follow = g_arm_grip_follow_roll_feedback && g_arm_task.gripper.view.active &&
        !freeze_targets;
    if (grip_follow && joint == ARM_JOINT_GRIP)
    {
        /* 夹爪 D 项抑制相对开合速度，手转腕带来的共同速度不产生制动力。 */
        velocity = g_arm_task.joint_feedback[ARM_JOINT_ROLL3].velocity_rad_s;
    }
    float kp = g_arm_task.control.joint_pid[joint].kp;
    float kd = g_arm_task.control.joint_pid[joint].kd;
    const ArmTransmission_t *transmission = &g_arm_transmission[joint];
    float scale = transmission->reversed ? -transmission->ratio : transmission->ratio;
    unsigned int sources = arm_task_torque_sources(g_arm_torque.mode);
    bool closed_loop = (sources & ARM_SOURCE_PD) != 0U;
    float closed_motor_nm = 0.0f;
    float total_motor_nm = 0.0f;
    bool sent;

    if (!isfinite(target) || !isfinite(kp) || !isfinite(kd) ||
        !isfinite(scale) || (transmission->ratio <= 0.0f))
    {
        return FaultCode_Make(FAULT_MODULE_MOTOR, FAULT_PHASE_SEND, (uint8_t)joint, FAULT_CHECK_CONTROL, FAULT_CONDITION_INVALID);
    }
    /* 先在控制侧限幅，再乘传动比/方向发送；驱动自身的协议限幅仍独立生效。 */
    if (!arm_task_limit_control_target(transmission, g_arm_task.joint_feedback[joint].angle_rad, &target))
    {
        return FaultCode_Make(FAULT_MODULE_MOTOR, FAULT_PHASE_SEND, (uint8_t)joint, FAULT_CHECK_CONTROL, FAULT_CONDITION_INVALID);
    }
    target *= scale;
    velocity *= scale;
    /* Power-conjugate conversion of fitted joint torque back to the motor side. */
    float gravity_motor_nm = (sources & ARM_SOURCE_GRAVITY) != 0U ? gravity_joint_nm / scale : 0.0f;
    /* Each coupled wrist drive gets half the common-axis effort, so the opening
     * torque difference receives no extra command. Existing grip limiting runs afterwards. */
    float friction_nm = 0.0f;
    float inertia_nm = 0.0f;
    if ((g_arm_application.timed_reference || g_arm_manual.active) && !freeze_targets)
    {
        uint32_t axis = joint == ARM_JOINT_GRIP ? ARM_JOINT_ROLL3 : joint;
        const float friction = g_arm_application.timed_reference
            ? g_arm_application.friction_nm[axis] : g_arm_manual.joint[axis].friction_nm;
        const float inertia = g_arm_application.timed_reference
            ? g_arm_application.inertia_nm[axis] : g_arm_manual.joint[axis].inertia_nm;
        if ((sources & ARM_SOURCE_FRICTION) != 0U)
        {
            friction_nm = friction * (joint >= ARM_JOINT_ROLL3 ? 0.5f : 1.0f);
        }
        if ((sources & ARM_SOURCE_INERTIA) != 0U) { inertia_nm = inertia; }
    }
    float dynamic_motor_nm = (friction_nm + inertia_nm) / scale;
    float gravity_dynamic = gravity_motor_nm + dynamic_motor_nm;
    const unsigned axis = joint == ARM_JOINT_GRIP ? ARM_JOINT_ROLL3 : joint;
    const bool supplemental = closed_loop && !freeze_targets && host.phase == HOST_ACTIVE;
    float requested = 0.0f;
    if (supplemental)
    {
        if (host.position_pid)
        {
            const ArmTransmission_t *source = &g_arm_transmission[axis];
            requested = g_arm_task.control.joint_pid[axis].i_output *
                (source->reversed ? -source->ratio : source->ratio);
        }
        else { requested = host.extra_joint_nm[axis]; }
    }
    if (joint >= ARM_JOINT_ROLL3) { requested *= 0.5f; }
    float extra_motor = requested / scale;
    float base_motor;
    if (!isfinite(target) || !isfinite(velocity) || !isfinite(dynamic_motor_nm))
    {
        return FaultCode_Make(FAULT_MODULE_MOTOR, FAULT_PHASE_SEND, (uint8_t)joint, FAULT_CHECK_CONTROL, FAULT_CONDITION_INVALID);
    }
    if (joint < ARM_DAMIAO_MOTOR_COUNT)
    {
        DM_Motor_MitCommand_t applied;
        float pd = closed_loop ? kp * (target - g_arm_task.motor_feedback[joint].angle_rad) +
            kd * (velocity - g_arm_task.motor_feedback[joint].velocity_rad_s) : 0.0f;
        base_motor = gravity_dynamic + pd;
        /* 旧补偿协议仍使用估算余量。本地 PID 的积分在公共算法内限幅。 */
        if (!host.position_pid)
        {
            extra_motor = fminf(fmaxf(extra_motor, fminf(0.0f, -tcp_cap[joint] - base_motor)),
                fmaxf(0.0f, tcp_cap[joint] - base_motor));
        }
        sent = DM_Motor_Ctrl(g_arm_dm_bus[joint], &g_arm_task.damiao_motor[joint],
                             target, velocity, closed_loop ? kp : 0.0f, closed_loop ? kd : 0.0f,
                             gravity_dynamic + extra_motor, 0U, &applied) == 0U;
        if (sent)
        {
            target = applied.pos;
            if (closed_loop) { kp = applied.kp; kd = applied.kd; }
            if (extra_motor != 0.0f) { extra_motor = applied.torq - gravity_dynamic; }
            else if ((sources & ARM_SOURCE_GRAVITY) != 0U && dynamic_motor_nm == 0.0f)
            { gravity_motor_nm = applied.torq; }
            /* 达妙内部 PD 无分项遥测，使用实际下发参数和当期反馈估算。 */
            closed_motor_nm = applied.kp * (applied.pos - g_arm_task.motor_feedback[joint].angle_rad) +
                applied.kd * (applied.vel - g_arm_task.motor_feedback[joint].velocity_rad_s);
            total_motor_nm = applied.torq + closed_motor_nm;
        }
    }
    else
    {
        RS05_Motor_MotionCommand_t applied;
        /* 连续位置外环在 H7，以电机侧 MIT 增益计算；电机内部位置/速度增益均为零。
         * 编码位置填 0 不参与控制，累计目标不经过 +/-12.57 的位置钳位。
         * 此处只用协议边界；夹爪的夹持限力以两轴控制侧力矩差单独约束。
         */
        float motor_angle = g_arm_task.joint_feedback[joint].angle_rad * scale;
        float motor_velocity = g_arm_task.motor_feedback[joint].velocity_rad_s;
        float torque;
        kp = fminf(fmaxf(kp, 0.0f), RS05_MOTOR_KP_MAX);
        kd = fminf(fmaxf(kd, 0.0f), RS05_MOTOR_KD_MAX);
        torque = closed_loop ? kp * (target - motor_angle) + kd * (velocity - motor_velocity) : 0.0f;
        if (!isfinite(torque)) { return FaultCode_Make(FAULT_MODULE_MOTOR, FAULT_PHASE_SEND, (uint8_t)joint, FAULT_CHECK_CONTROL, FAULT_CONDITION_INVALID); }
        if (hand_wrist && joint == ARM_JOINT_ROLL3)
        {
            /* 手扶时限制腕轴的抗扭力矩。0.60 N·m 是关节侧 PD 上限。 */
            const float limit = 0.60f / fabsf(scale);
            torque = fminf(fmaxf(torque, -limit), limit);
        }
        closed_motor_nm = torque;
        torque += gravity_dynamic;
        if (!isfinite(torque)) { return FaultCode_Make(FAULT_MODULE_MOTOR, FAULT_PHASE_SEND, (uint8_t)joint, FAULT_CHECK_CONTROL, FAULT_CONDITION_INVALID); }
        base_motor = torque;
        if (!host.position_pid)
        {
            extra_motor = fminf(fmaxf(extra_motor, fminf(0.0f, -tcp_cap[joint] - base_motor)),
                fmaxf(0.0f, tcp_cap[joint] - base_motor));
        }
        {
            /* 开合坐标 c=g-r 上的广义力是两台电机控制侧力矩之差；限力只约束差值，
             * Roll3 仍按协议上限出力，腕转不会被夹持限力削弱。 */
            float opposing_limit = g_arm_task.gripper.view.opposing_torque_limit_nm;
            torque = fminf(fmaxf(torque, -RS05_MOTOR_TORQUE_MAX), RS05_MOTOR_TORQUE_MAX);
            if (joint == ARM_JOINT_ROLL3)
            {
                g_arm_opposing_roll_torque_nm = (torque + extra_motor) * scale;
                g_arm_opposing_roll_valid = true;
            }
            else if (closed_loop && grip_follow && isfinite(opposing_limit) && opposing_limit > 0.0f)
            {
                /* 按实测腕角保持开度时，独立限制夹爪的相对开度控制力矩。 */
                float limit = opposing_limit / fabsf(scale);
                torque = fminf(fmaxf(torque, -limit), limit);
            }
            else if (closed_loop && !grip_follow && g_arm_task.gripper.view.active && g_arm_opposing_roll_valid &&
                     isfinite(opposing_limit) && opposing_limit > 0.0f)
            {
                float opposing = (torque + extra_motor) * scale - g_arm_opposing_roll_torque_nm;
                float clamped = fminf(fmaxf(opposing, -opposing_limit), opposing_limit);
                /* 始终保持现有夹持差值上限，修正量属于共轴补偿的实现误差。 */
                if (extra_motor != 0.0f) { extra_motor += (clamped - opposing) / scale; }
                else
                {
                    torque = fminf(fmaxf(torque + (clamped - opposing) / scale,
                        -RS05_MOTOR_TORQUE_MAX), RS05_MOTOR_TORQUE_MAX);
                }
            }
        }
        base_motor = torque;
        torque = fminf(fmaxf(torque + extra_motor, -RS05_MOTOR_TORQUE_MAX), RS05_MOTOR_TORQUE_MAX);
        RS05_Motor_Status_e status = RS05_Motor_ControlMotion(&hfdcan2,
            &g_arm_task.rs05_motor[joint - ARM_JOINT_ROLL3], 0.0f, 0.0f, 0.0f, 0.0f, torque, &applied);
        sent = (status == RS05_MOTOR_OK) || (status == RS05_MOTOR_CLAMPED);
        if (sent)
        {
            total_motor_nm = applied.torque_nm;
            if (extra_motor != 0.0f) { extra_motor = total_motor_nm - base_motor; }
            else
            {
                if (!closed_loop && dynamic_motor_nm == 0.0f && (sources & ARM_SOURCE_GRAVITY) != 0U)
                { gravity_motor_nm = total_motor_nm; }
                if (closed_loop && dynamic_motor_nm == 0.0f) { closed_motor_nm = total_motor_nm - gravity_motor_nm; }
            }
        }
    }
    if (!sent)
    {
        return FaultCode_Make(FAULT_MODULE_CAN, FAULT_PHASE_SEND, (uint8_t)joint, FAULT_CHECK_QUEUE, FAULT_CONDITION_FAILED);
    }
    if (host.epoch)
    {
        const uint8_t bit = (uint8_t)(1U << joint);
        host.base_motor_nm[joint] = base_motor;
        host.sent_joint_nm[joint] = extra_motor * scale;
        if (supplemental)
        {
            host.sent_mask |= bit;
            if (fabsf(requested - host.sent_joint_nm[joint]) > 0.02f) { host.limited_mask |= bit; }
#if defined(__ARM_ARCH_7EM__)
            arm_task_note_tx(joint);
#endif
        }
    }
    target /= scale;
    g_arm_torque.friction[joint] = friction_nm;
    g_arm_torque.inertia[joint] = inertia_nm;
    g_arm_torque.gravity[joint] = gravity_motor_nm * scale;
    g_arm_torque.closed[joint] = (closed_motor_nm + (host.position_pid ? extra_motor : 0.0f)) * scale;
    g_arm_torque.total[joint] = total_motor_nm * scale;
    g_arm_torque.valid |= (uint8_t)(1U << joint);
    g_arm_task.control.applied_target_rad[joint] = target;
    if (joint == ARM_JOINT_GRIP && (!freeze_targets || !g_arm_motion_schedule[joint].motion_started))
    {
        /* 与本次夹爪下发使用同一腕角。冻结旧目标时同时保留它原来的开合坐标。 */
        const float roll = grip_follow ? g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad :
            g_arm_task.control.applied_target_rad[ARM_JOINT_ROLL3];
        g_arm_applied_grip_coordinate_rad = target - roll;
    }
    /* 回写驱动限幅/冻结结果，遥控恢复后不回放掉线期间的 Keil 目标修改。 */
    g_arm_task.control.joint_target_rad[joint] = target;
    g_arm_task.control.joint_pid[joint].kp = kp;
    g_arm_task.control.joint_pid[joint].kd = kd;
    g_arm_motion_schedule[joint].motion_started = true;
    return FAULT_NONE;
}

/** @brief 一轴的诊断/许可/使能确认/运控；返回错误，不锁存或停用其他轴。 */
static FaultCode_t arm_task_control_joint(uint32_t joint, const ArmTaskCommand_t *input,
                                           uint32_t now_ms, bool management_due, bool motion_due,
                                           float gravity_joint_nm)
{
    const ArmJointFeedback_t *feedback = &g_arm_task.joint_feedback[joint];
    FaultCode_t error = arm_task_feedback_status(joint, now_ms);
    bool was_disabled = joint < ARM_DAMIAO_MOTOR_COUNT
        ? g_arm_task.damiao_motor[joint].Command.state == DM_ENABLE_DISABLED
        : g_arm_task.rs05_motor[joint - ARM_JOINT_ROLL3].enable.state == RS05_ENABLE_DISABLED;
    bool ready;
    bool was_active = arm_task_axis_active(joint);

    if (!input->enabled) { g_arm_motion_schedule[joint].motion_started = false; }
    if (input->enabled && error != FAULT_NONE)
    {
        /* 恢复后本轴重新对齐并确认使能，不能拿掉线前的目标直接继续。 */
        if (joint < ARM_DAMIAO_MOTOR_COUNT) { g_arm_task.damiao_motor[joint].Command.state = DM_ENABLE_DISABLED; }
        else { g_arm_task.rs05_motor[joint - ARM_JOINT_ROLL3].enable.state = RS05_ENABLE_DISABLED; }
        g_arm_motion_schedule[joint].motion_started = false;
        return error;
    }
    if (input->enabled && was_disabled && management_due &&
        (feedback->state == 0U || feedback->state == (joint < ARM_DAMIAO_MOTOR_COUNT ? 1U : 2U)))
    {
        g_arm_task.control.joint_target_rad[joint] = feedback->angle_rad;
    }
    if (joint < ARM_DAMIAO_MOTOR_COUNT)
    {
        DM_ManageResult_e result = DM_Motor_Manage(&g_arm_task.damiao_motor[joint], g_arm_dm_bus[joint],
            input->enabled, management_due, feedback->state, feedback->sequence, now_ms, ARM_FEEDBACK_TIMEOUT_MS);
        if (result == DM_MANAGE_SEND_FAILED) { return FaultCode_Make(FAULT_MODULE_CAN, FAULT_PHASE_START, (uint8_t)joint, FAULT_CHECK_QUEUE, FAULT_CONDITION_FAILED); }
        if (result == DM_MANAGE_TIMEOUT) { return FaultCode_Make(FAULT_MODULE_MOTOR, FAULT_PHASE_START, (uint8_t)joint, FAULT_CHECK_ENABLE, FAULT_CONDITION_TIMEOUT); }
        if (result == DM_MANAGE_NOT_READY)
        {
            if (was_active) { g_arm_motion_schedule[joint].motion_started = false; }
            return FaultCode_Make(FAULT_MODULE_MOTOR, FAULT_PHASE_START, (uint8_t)joint, FAULT_CHECK_ENABLE, FAULT_CONDITION_NOT_READY);
        }
    }
    else
    {
        RS05_ManageResult_e result = RS05_Motor_Manage(&g_arm_task.rs05_motor[joint - ARM_JOINT_ROLL3], &hfdcan2,
            input->enabled, management_due, feedback->state, feedback->sequence, now_ms, ARM_FEEDBACK_TIMEOUT_MS);
        if (result == RS05_MANAGE_SEND_FAILED) { return FaultCode_Make(FAULT_MODULE_CAN, FAULT_PHASE_START, (uint8_t)joint, FAULT_CHECK_QUEUE, FAULT_CONDITION_FAILED); }
        if (result == RS05_MANAGE_TIMEOUT) { return FaultCode_Make(FAULT_MODULE_MOTOR, FAULT_PHASE_START, (uint8_t)joint, FAULT_CHECK_ENABLE, FAULT_CONDITION_TIMEOUT); }
        if (result == RS05_MANAGE_NOT_READY)
        {
            if (was_active) { g_arm_motion_schedule[joint].motion_started = false; }
            return FaultCode_Make(FAULT_MODULE_MOTOR, FAULT_PHASE_START, (uint8_t)joint, FAULT_CHECK_ENABLE, FAULT_CONDITION_NOT_READY);
        }
    }
    ready = arm_task_axis_active(joint);
    if (!input->enabled || !ready)
    {
        if (!input->enabled) { g_arm_motion_schedule[joint].motion_started = false; return error; }
        return FAULT_NONE;
    }
    if (motion_due)
    {
        error = arm_task_send_motion(joint, input->freeze_targets, gravity_joint_nm);
        if (error == FAULT_NONE) { g_arm_motion_schedule[joint].motion_time_ms = now_ms; }
        return error;
    }
    return FAULT_NONE;
}

/** @brief 固定八轴逐一处理；任何一轴失败都继续处理后续轴，错误只用于观测/灯效。 */
/** @brief Admit application commands and revoke references before any actuator update. */
static float arm_task_update_application(const ArmTaskCommand_t *input, uint32_t now_ms,
                                         bool motion_limit_enabled, bool *recovery)
{
    uint32_t joint;
    float application_dt = 0.0f;
    bool recovering = false;
    if (input->application_control)
    {
        uint32_t elapsed_ms = g_arm_application.time_initialized
            ? (uint32_t)(now_ms - g_arm_application.time_ms) : 0U;
        bool new_request = input->application_request_update;
        /* Non-target clamp actions also set application_stop. Only an explicit STOP may
         * pass the recovery gate and operate on the existing mode. */
        bool explicit_stop = input->application_stop && (!input->gripper_request_update ||
            input->gripper_request.action == ARM_GRIPPER_STOP);
        bool admitted = input->enabled && !input->freeze_targets && input->application_lease_valid;
        recovering = elapsed_ms > ARM_MAX_CONTROL_GAP_MS;
        if (input->application_session != g_arm_application.session)
        {
            /* USB 新会话以 STOP 开始，动作编号可从头计数，旧动作不能被新租约续跑。 */
            g_arm_application.session = input->application_session;
            g_arm_application.fault_code = FAULT_NONE;
            g_arm_application.first_fault = FAULT_NONE;
            g_arm_application.first_fault_request_id = 0U;
            g_arm_application.timed_reference = false;
            g_arm_task.gripper.view.request_id = 0U;
            g_arm_application.stopping = true;
        }
        if (new_request && !explicit_stop && (!input->application_timed_reference ||
            input->application_trajectory_time_ms == 0U))
        {
            g_arm_application.first_fault = FAULT_NONE;
            g_arm_application.first_fault_request_id = 0U;
            g_arm_application.fault_code = FAULT_NONE;
        }
        application_dt = fminf((float)elapsed_ms * 0.001f, 0.001f * (float)ARM_MAX_CONTROL_GAP_MS);
        g_arm_application.time_initialized = true;
        g_arm_application.time_ms = now_ms;
        if (recovering && (!new_request || !explicit_stop))
        {
            /* The old target is discarded. A request received in this cycle keeps
             * its own ID and cannot inherit the completion of the recovery hold. */
            if (new_request)
            {
                g_arm_application.request_id = input->application_request_id;
                g_arm_application.target_mask = 0U;
            }
            g_arm_application.timed_reference = false;
            g_arm_application.accepted = false;
            g_arm_application.completed = false;
            g_arm_application.stopping = true;
            if (g_arm_application.fault_code == FAULT_NONE)
            { g_arm_application.fault_code = FaultCode_Make(FAULT_MODULE_ARM, FAULT_PHASE_RUN, FAULT_OBJECT_ALL, FAULT_CHECK_PERIOD, FAULT_CONDITION_TIMEOUT); }
        }
        else if (new_request)
        {
            bool motor_debug = input->application_motor_debug;
            /* STOP沿当前模式制动；其余新请求明确切换独立电机/夹爪模式。
             * 切换时先退出联动并对齐RS05目标，不能把旧模式的轨迹带入新模式。 */
            if (!input->application_stop || (input->gripper_request_update &&
                input->gripper_request.action != ARM_GRIPPER_STOP))
            {
                if (motor_debug != g_arm_application.motor_debug)
                {
                    for (joint = ARM_JOINT_ROLL3; joint < ARM_JOINT_COUNT; ++joint)
                    {
                        g_arm_application.initialized[joint] = false;
                        g_arm_task.control.joint_target_rad[joint] = g_arm_task.joint_feedback[joint].angle_rad;
                    }
                }
                g_arm_application.motor_debug = motor_debug;
            }
            if (motor_debug)
            {
                if ((input->target_update_mask & 0xC0U) != 0U || !g_arm_local_gripper_home)
                { ArmGripper_CancelMotion(&g_arm_task.gripper, FAULT_NONE); }
            }
            g_arm_application.request_id = input->application_request_id;
            g_arm_application.target_mask = input->target_update_mask;
            g_arm_application.fault_code = admitted || explicit_stop ? FAULT_NONE :
                FaultCode_Make(FAULT_MODULE_ARM, FAULT_PHASE_START, FAULT_OBJECT_ALL, FAULT_CHECK_PERMISSION, FAULT_CONDITION_DENIED);
            for (joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
            {
                if ((input->target_update_mask & (uint8_t)(1U << joint)) != 0U &&
                    (!arm_task_axis_active(joint) || !g_arm_task.joint_feedback[joint].valid))
                {
                    admitted = false;
                    if (g_arm_application.fault_code == FAULT_NONE)
                    { g_arm_application.fault_code = FaultCode_Make(FAULT_MODULE_ARM, FAULT_PHASE_START, (uint8_t)joint, FAULT_CHECK_FEEDBACK, FAULT_CONDITION_MISSING); }
                }
                if (motion_limit_enabled && (input->target_update_mask & (uint8_t)(1U << joint)) != 0U &&
                    (!isfinite(g_arm_task.control.motion_limit[joint].speed_rad_s) ||
                     g_arm_task.control.motion_limit[joint].speed_rad_s <= 0.0f ||
                     !isfinite(g_arm_task.control.motion_limit[joint].acceleration_rad_s2) ||
                     g_arm_task.control.motion_limit[joint].acceleration_rad_s2 <= 0.0f))
                {
                    admitted = false;
                    if (g_arm_application.fault_code == FAULT_NONE)
                    { g_arm_application.fault_code = FaultCode_Make(FAULT_MODULE_ARM, FAULT_PHASE_START, (uint8_t)joint, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID); }
                }
            }
            if (admitted && input->application_timed_reference)
            {
                g_arm_application.fault_code = arm_task_check_timed_reference(input);
                admitted = g_arm_application.fault_code == FAULT_NONE;
                if (admitted)
                {
                    /* Compute once per accepted ROS point, before replacing its predecessor. */
                    float elapsed_s = g_arm_application.timed_reference
                        ? 0.001f * (float)(input->application_trajectory_time_ms - g_arm_application.trajectory_time_ms)
                        : 0.0f;
                    ArmDynamics_Friction(input->application_velocity_rad_s, g_arm_application.friction_nm);
                    ArmDynamics_Inertia(input->application_velocity_rad_s, g_arm_application.reference_velocity,
                                        elapsed_s, g_arm_application.inertia_nm);
                    g_arm_application.trajectory_time_ms = input->application_trajectory_time_ms;
                    memcpy(g_arm_application.reference_position, input->joint_target_rad,
                           sizeof(g_arm_application.reference_position));
                    memcpy(g_arm_application.reference_velocity, input->application_velocity_rad_s,
                           sizeof(g_arm_application.reference_velocity));
                }
            }
            g_arm_application.timed_reference = admitted && input->application_timed_reference;
            g_arm_application.accepted = admitted || input->application_stop;
            g_arm_application.completed = false;
            if (admitted && !input->application_stop)
            {
                g_arm_application.stopping = false;
            }
            else { g_arm_application.stopping = true; }
        }
        if (!input->application_lease_valid || input->freeze_targets)
        {
            g_arm_application.stopping = true;
            g_arm_application.accepted = false;
            if (g_arm_application.fault_code == FAULT_NONE)
            {
                /* Distinguish a live USB owner frozen by RC from a genuinely expired lease. */
                g_arm_application.fault_code = !input->application_lease_valid
                    ? FaultCode_Make(FAULT_MODULE_ARM, FAULT_PHASE_RUN, FAULT_OBJECT_ALL, FAULT_CHECK_LEASE, FAULT_CONDITION_TIMEOUT)
                    : FaultCode_Make(FAULT_MODULE_REMOTE, FAULT_PHASE_RUN, FAULT_OBJECT_ALL, FAULT_CHECK_PERMISSION, FAULT_CONDITION_DENIED);
            }
        }
        if (g_arm_application.timed_reference &&
            (!input->enabled || g_arm_application.stopping))
        {
            g_arm_application.timed_reference = false;
            g_arm_application.stopping = true;
            g_arm_application.accepted = false;
            if (g_arm_application.fault_code == FAULT_NONE)
            { g_arm_application.fault_code = FaultCode_Make(FAULT_MODULE_TRAJECTORY, FAULT_PHASE_RUN, FAULT_OBJECT_ALL, FAULT_CHECK_PERMISSION, FAULT_CONDITION_DENIED); }
        }
        if (g_arm_application.timed_reference)
        {
            /* 丢失任意轴即撤销整条轨迹，后续动作必须从新的起点开始。 */
            for (joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
            {
                if (!g_arm_task.joint_feedback[joint].valid || g_arm_task.joint_feedback[joint].fault ||
                    !arm_task_axis_active(joint))
                {
                    g_arm_application.timed_reference = false;
                    g_arm_application.stopping = true;
                    g_arm_application.accepted = false;
                    if (g_arm_application.fault_code == FAULT_NONE)
                    { g_arm_application.fault_code = FaultCode_Make(FAULT_MODULE_ARM, FAULT_PHASE_RUN, (uint8_t)joint, FAULT_CHECK_FEEDBACK, FAULT_CONDITION_MISSING); }
                    break;
                }
            }
        }
    }
    else { g_arm_application.timed_reference = false; }
    *recovery = recovering;
    return application_dt;
}

/** @brief Plan due CAN targets together, including the two coupled axes. */
static void arm_task_plan_motion(uint32_t now_ms, bool motion_due[ARM_JOINT_COUNT])
{
    uint32_t joint;
    /* 每轮先固定发帧计划，避免先发送Roll3后改变grip本轮的判定。
     * 无补发追赶；延迟后只用最新反馈计算一次。无符号差支持ms计数回绕。 */
    g_arm_opposing_roll_valid = false;
    for (joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        uint32_t period_ms = g_arm_task.control.period_ms[joint];
        if (period_ms == 0U) { period_ms = 1U; }
        motion_due[joint] = !g_arm_motion_schedule[joint].motion_started ||
            (uint32_t)(now_ms - g_arm_motion_schedule[joint].motion_time_ms) >= period_ms;
    }
    if (g_arm_task.gripper.view.active)
    {
        uint32_t period_ms = g_arm_task.control.period_ms[ARM_JOINT_ROLL3];
        uint32_t grip_period_ms = g_arm_task.control.period_ms[ARM_JOINT_GRIP];
        bool due;
        if (grip_period_ms > period_ms) { period_ms = grip_period_ms; }
        if (period_ms == 0U) { period_ms = 1U; }
        due = !g_arm_motion_schedule[ARM_JOINT_ROLL3].motion_started || !g_arm_motion_schedule[ARM_JOINT_GRIP].motion_started ||
            ((uint32_t)(now_ms - g_arm_motion_schedule[ARM_JOINT_ROLL3].motion_time_ms) >= period_ms &&
             (uint32_t)(now_ms - g_arm_motion_schedule[ARM_JOINT_GRIP].motion_time_ms) >= period_ms);
        motion_due[ARM_JOINT_ROLL3] = due;
        motion_due[ARM_JOINT_GRIP] = due;
    }
}

/** @brief Evaluate and publish the result of the cycle after actuator dispatch. */
static void arm_task_finish_cycle(const ArmTaskCommand_t *input, uint32_t motor_clock_ms)
{
    uint32_t joint;
    if (input->application_control)
    {
        /* 定时轨迹由 ROS 根据实测反馈判定到位，H7 的到位位用于本地动作。 */
        bool complete = g_arm_application.accepted && !g_arm_application.timed_reference;
        for (joint = 0U; complete &&
             joint < (g_arm_application.motor_debug ? ARM_JOINT_COUNT : ARM_DAMIAO_MOTOR_COUNT); ++joint)
        {
            if (g_arm_application.stopping)
            {
                /* 已失联的轴由驱动保护；有效轴完成制动后才确认保持。 */
                complete = !g_arm_application.initialized[joint] ||
                    g_arm_application.velocity[joint] == 0.0f;
            }
            else if ((g_arm_application.target_mask & (uint8_t)(1U << joint)) != 0U)
            {
                float goal = g_arm_application.requested_goal[joint];
                complete = g_arm_task.joint_feedback[joint].valid &&
                    fabsf(g_arm_task.joint_feedback[joint].angle_rad - goal) < 0.01f &&
                    fabsf(g_arm_task.joint_feedback[joint].velocity_rad_s) < 0.02f;
            }
        }
        if (!g_arm_application.motor_debug && g_arm_task.gripper.view.request_id == g_arm_application.request_id)
        {
            if (g_arm_application.accepted)
            { g_arm_application.fault_code = g_arm_task.gripper.view.fault_code; }
            g_arm_application.accepted = g_arm_application.accepted &&
                (g_arm_task.gripper.view.fault_code == FAULT_NONE);
            complete = complete && g_arm_task.gripper.view.phase == ARM_GRIPPER_DONE;
        }
        /* Store the rejecting frame before a subsequent STOP advances the request ID. */
        if (g_arm_application.request_id != 0U && g_arm_application.first_fault == FAULT_NONE &&
            g_arm_application.fault_code != FAULT_NONE)
        {
            g_arm_application.first_fault = g_arm_application.fault_code;
            g_arm_application.first_fault_request_id = g_arm_application.request_id;
            ArmFaultSystem_Report(g_arm_application.session, g_arm_application.request_id,
                                  g_arm_application.fault_code);
        }
        g_arm_application.completed = g_arm_application.accepted && complete;
    }
    g_arm_application.enabled = input->enabled;
    g_arm_application.lease_valid = input->application_control && input->application_lease_valid;
    g_arm_application.gripper_snapshot = g_arm_task.gripper.view;
    arm_task_publish_snapshot(arm_task_feedback_sample_ms, motor_clock_ms);
}

/** @brief Advance the Roll3/grip pair and commit only coupled targets. */
/**
 * @brief 手扶时按实测角速度跟随，低于阈值的首个周期锁存实测角。
 * @note 锁角后仍以 1 rad/s 的目标斜坡到达锁存角。
 */
static float arm_task_hand_target(uint32_t joint, float target, float elapsed_s, bool can_follow)
{
    const ArmJointFeedback_t *feedback = &g_arm_task.joint_feedback[joint];
    if (!g_arm_hand_guiding.joint[joint].initialized)
    {
        g_arm_hand_guiding.joint[joint].initialized = true;
        g_arm_hand_guiding.joint[joint].goal_rad = feedback->angle_rad;
        return feedback->angle_rad;
    }
    bool moving = can_follow && fabsf(feedback->velocity_rad_s) >= 0.2f;
    if (moving || g_arm_hand_guiding.joint[joint].moving)
    {
        g_arm_hand_guiding.joint[joint].goal_rad = feedback->angle_rad;
    }
    g_arm_hand_guiding.joint[joint].moving = moving;
    float error = g_arm_hand_guiding.joint[joint].goal_rad - target;
    const float maximum_step = 1.0f * elapsed_s;
    return target + fminf(maximum_step, fmaxf(-maximum_step, error));
}

/**
 * @brief 校验本地姿态许可，沿当前运控目标接续位置和斜坡速度。
 * @note 本地动作斜坡始终启用；开启安全限幅时，两项安全上限都必须更宽。
 */
static float arm_task_prepare_local_pose(ArmLocalPose_e pose, bool start, uint32_t now_ms,
                                        bool safety_enabled)
{
    if (pose == ARM_LOCAL_POSE_NONE)
    {
        g_arm_local_pose.pose = ARM_LOCAL_POSE_NONE;
        g_arm_local_pose.running = false;
        return 0.0f;
    }

    bool continuing = g_arm_local_pose.running;
    bool starting = pose != g_arm_local_pose.pose || (start && !continuing);
    uint32_t elapsed_ms = starting && !continuing
        ? 0U : (uint32_t)(now_ms - g_arm_local_pose.time_ms);
    g_arm_local_pose.pose = pose;
    g_arm_local_pose.time_ms = now_ms;
    if (!starting && !g_arm_local_pose.running) { return 0.0f; }
    g_arm_local_pose.running = elapsed_ms <= ARM_MAX_CONTROL_GAP_MS;
    for (uint32_t joint = 0U; joint < ARM_JOINT_ROLL3 && g_arm_local_pose.running; ++joint)
    {
        float speed = g_arm_task.control.motion_limit[joint].speed_rad_s;
        float acceleration = g_arm_task.control.motion_limit[joint].acceleration_rad_s2;
        g_arm_local_pose.running = arm_task_feedback_status(joint, now_ms) == FAULT_NONE &&
            arm_task_axis_active(joint) && (!safety_enabled ||
                (isfinite(speed) && speed > g_arm_local_poses[pose].speed_rad_s &&
                 isfinite(acceleration) && acceleration > g_arm_local_poses[pose].acceleration_rad_s2));
    }
    if (starting && g_arm_local_pose.running)
    {
        g_arm_local_pose.roll_requested = false;
        for (uint32_t joint = 0U; joint < ARM_JOINT_ROLL3 && !continuing; ++joint)
        {
            if (g_arm_motion_schedule[joint].motion_started)
            {
                g_arm_task.control.joint_target_rad[joint] = g_arm_task.control.applied_target_rad[joint];
            }
            else
            {
                g_arm_task.control.joint_target_rad[joint] = g_arm_task.joint_feedback[joint].angle_rad;
                g_arm_application.velocity[joint] = 0.0f;
            }
        }
    }
    return (float)elapsed_ms * 0.001f;
}

/** Resolve HOME, local pose and stick selection for this tick. */
static bool arm_task_select_local_gripper(ArmGripperRequest_t *local, bool start_home,
    bool external_request, bool remote_increment, const ArmGripperFeedback_t *pair)
{
    bool local_request_selected = false;
    if (start_home)
    {
        *local = (ArmGripperRequest_t){.action = ARM_GRIPPER_HOME};
        g_arm_local_gripper_home = true;
        local_request_selected = true;
    }
    else if (!external_request && g_arm_local_pose.running && !g_arm_local_pose.roll_requested &&
             !g_arm_task.gripper.home_sequence && pair->valid && pair->ready &&
             (g_arm_remote_gripper || !g_arm_task.gripper.view.active ||
              g_arm_task.gripper.view.phase == ARM_GRIPPER_DONE ||
              (g_arm_task.gripper.action == ARM_GRIPPER_ROLL && !g_arm_task.gripper.timed_roll &&
               g_arm_task.gripper.view.phase == ARM_GRIPPER_MOVING) ||
              (g_arm_task.gripper.view.phase == ARM_GRIPPER_FAILED &&
               FaultCode_Check(g_arm_task.gripper.view.fault_code) == FAULT_CHECK_LEASE)))
    {
        const float turn_rad = 6.283185307f;
        float goal = g_arm_local_poses[g_arm_local_pose.pose].joint_rad[ARM_JOINT_ROLL3];
        float from = g_arm_task.gripper.view.active
            ? g_arm_task.gripper.view.roll_target_rad : pair->roll_rad;
        goal += roundf((from - goal) / turn_rad) * turn_rad;
        *local = (ArmGripperRequest_t){
            .action = ARM_GRIPPER_ROLL,
            .roll_update = true,
            .roll_target_rad = goal,
        };
        g_arm_local_pose.roll_requested = true;
        local_request_selected = true;
    }
    if (remote_increment || (g_arm_remote_gripper && local_request_selected))
    {
        float roll_goal = local_request_selected ? local->roll_target_rad :
            (g_arm_task.gripper.view.active ? g_arm_task.gripper.goal_roll_rad : pair->roll_rad);
        *local = (ArmGripperRequest_t){.action = ARM_GRIPPER_OPENING,
            .roll_update = true, .roll_target_rad = roll_goal};
        local_request_selected = true;
    }
    return local_request_selected;
}

/** Resolve coupled-axis limits and integrate the local stick from the held coordinate. */
static void arm_task_prepare_gripper_target(ArmGripperRequest_t *local, bool selected,
    const ArmGripperFeedback_t *pair, float stick, uint32_t now_ms)
{
    ArmGripper_t *gripper = &g_arm_task.gripper;
    /* 耦合动作使用同一组安全上限，保留无效配置供夹爪状态机拒绝。 */
    float roll_speed = g_arm_task.control.motion_limit[ARM_JOINT_ROLL3].speed_rad_s;
    float grip_speed = g_arm_task.control.motion_limit[ARM_JOINT_GRIP].speed_rad_s;
    float roll_acceleration = g_arm_task.control.motion_limit[ARM_JOINT_ROLL3].acceleration_rad_s2;
    float grip_acceleration = g_arm_task.control.motion_limit[ARM_JOINT_GRIP].acceleration_rad_s2;
    if (local->timed_roll)
    {
        /* 滚动参考只更新腕轴。开合轨迹由 H7 的控制周期推进。 */
        local->value = arm_task_timed_grip_coordinate();
    }
    local->speed_rad_s = isfinite(roll_speed) && roll_speed > 0.0f &&
        isfinite(grip_speed) && grip_speed > 0.0f ? fminf(roll_speed, grip_speed) : NAN;
    local->acceleration_rad_s2 = isfinite(roll_acceleration) && roll_acceleration > 0.0f &&
        isfinite(grip_acceleration) && grip_acceleration > 0.0f
            ? fminf(roll_acceleration, grip_acceleration) : NAN;
    if (selected && local->action == ARM_GRIPPER_OPENING)
    {
        /* 摇杆设置归一化速度，按当前周期累加开度，保持已有腕轴目标。 */
        float coordinate = gripper->view.active
            ? (g_arm_remote_gripper ? gripper->goal_coordinate_rad : gripper->coordinate_target_rad)
            : pair->drive_rad - pair->roll_rad;
        float opening = (coordinate - gripper->view.closed_coordinate_rad) / gripper->travel_rad;
        uint32_t elapsed_ms = gripper->time_initialized
            ? (uint32_t)(now_ms - gripper->last_time_ms) : 0U;
        if (elapsed_ms <= ARM_MAX_CONTROL_GAP_MS && isfinite(local->speed_rad_s))
        {
            const float dt = (float)elapsed_ms * 0.001f;
            const float command = fminf(1.0f, fmaxf(-1.0f, stick));
            opening += dt * command * local->speed_rad_s / fabsf(gripper->travel_rad);
        }
        local->value = fminf(1.0f, fmaxf(0.0f, opening));
        g_arm_remote_gripper = isfinite(local->speed_rad_s) &&
            isfinite(local->acceleration_rad_s2);
    }
}

/** @brief 在 H7 周期内独立处理新鲜的上位机开度，为实测及即将执行的腕速预留余量。 */
static void arm_task_advance_timed_opening(ArmGripper_t *gripper, float measured_roll_speed,
                                          uint32_t elapsed_ms)
{
    if (elapsed_ms == 0U || elapsed_ms > ARM_MAX_CONTROL_GAP_MS) { return; }
    if (!isfinite(gripper->speed_rad_s) || !isfinite(gripper->acceleration_rad_s2)) { return; }

    const float wrist_speed = fmaxf(fabsf(measured_roll_speed), fabsf(gripper->roll_velocity_rad_s));
    const float opening_speed = fmaxf(0.0f, gripper->speed_rad_s - wrist_speed);
    if (opening_speed == 0.0f)
    {
        /* 联动已用完可用速度，保持当前开合坐标，恢复余量后从零开合速度接续。 */
        gripper->coordinate_velocity_rad_s = 0.0f;
        return;
    }
    bool stop = host.phase != HOST_ACTIVE || host.opening < 0.0f || host.opening > 1.0f ||
        !isfinite(host.opening);
    const float goal = stop ? gripper->coordinate_target_rad :
        gripper->view.closed_coordinate_rad + host.opening * gripper->travel_rad;
    float velocity = gripper->coordinate_velocity_rad_s;
    float target = ArmMotion_Advance(gripper->coordinate_target_rad, &velocity, goal,
        opening_speed, gripper->acceleration_rad_s2, (float)elapsed_ms * 0.001f, stop);
    /* 腕速可能在两个控制周期之间占用余量。该周期的开合位移仍限制在剩余速度内。 */
    const float max_step = opening_speed * (float)elapsed_ms * 0.001f;
    const float step = target - gripper->coordinate_target_rad;
    gripper->coordinate_target_rad += fminf(max_step, fmaxf(-max_step, step));
    gripper->coordinate_velocity_rad_s = fminf(opening_speed, fmaxf(-opening_speed, velocity));
}

/** Commit both wrist targets together after checking the coupled travel limits. */
static void arm_task_commit_gripper_targets(float measured_roll_rad)
{
    ArmGripper_t *gripper = &g_arm_task.gripper;
    if (g_arm_task.gripper.view.active)
    {
        if (g_arm_grip_follow_roll_feedback)
        {
            /* 开度坐标 c=g-r 使用实测腕角，避免跟随阈值或斜坡延迟被当成开合。 */
            gripper->view.drive_target_rad = measured_roll_rad + gripper->coordinate_target_rad;
        }
        for (uint32_t joint = ARM_JOINT_ROLL3; joint < ARM_JOINT_COUNT; ++joint)
        {
            const ArmTransmission_t *transmission = &g_arm_transmission[joint];
            float desired = (joint == ARM_JOINT_ROLL3 ? g_arm_task.gripper.view.roll_target_rad
                : g_arm_task.gripper.view.drive_target_rad);
            float limited = desired;
            /* 联动时不能仅钳位一台电机而改变开合坐标；越界前两轴一起停止。 */
            if (!arm_task_limit_control_target(transmission,
                    g_arm_task.joint_feedback[joint].angle_rad, &limited) ||
                fabsf(limited - desired) > 0.00001f)
            {
                ArmGripper_CancelMotion(&g_arm_task.gripper,
                    FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_RUN, (uint8_t)joint, FAULT_CHECK_POSITION, FAULT_CONDITION_ABOVE));
                break;
            }
        }
    }
    if (g_arm_application.timed_reference && (!g_arm_task.gripper.view.active ||
        !g_arm_task.gripper.timed_roll))
    {
        g_arm_application.timed_reference = false;
        g_arm_application.stopping = true;
        g_arm_application.accepted = false;
        g_arm_application.fault_code = g_arm_task.gripper.view.fault_code;
    }
    if (g_arm_task.gripper.view.active)
    {
        g_arm_task.control.joint_target_rad[ARM_JOINT_ROLL3] = g_arm_task.gripper.view.roll_target_rad;
        g_arm_task.control.joint_target_rad[ARM_JOINT_GRIP] = g_arm_task.gripper.view.drive_target_rad;
    }
}

static void arm_task_update_gripper(const ArmTaskCommand_t *input, bool motion_limit_enabled,
                                    uint32_t now_ms, float hand_dt)
{
    const ArmJointFeedback_t *roll = &g_arm_task.joint_feedback[ARM_JOINT_ROLL3];
    const ArmJointFeedback_t *grip = &g_arm_task.joint_feedback[ARM_JOINT_GRIP];
    float direction = g_arm_transmission[ARM_JOINT_GRIP].reversed ? -1.0f : 1.0f;
    float closing = g_arm_task.gripper.travel_rad < 0.0f ? 1.0f : -1.0f;
    ArmGripperFeedback_t pair = {
        .roll_rad = roll->angle_rad, .roll_velocity_rad_s = roll->velocity_rad_s,
        .drive_rad = grip->angle_rad, .drive_velocity_rad_s = grip->velocity_rad_s,
        .closing_torque_nm = g_arm_task.motor_feedback[ARM_JOINT_GRIP].torque_nm * direction * closing,
        .sequence = grip->sequence,
        .valid = roll->valid && grip->valid && !roll->fault && !grip->fault && !g_arm_pair_rebase_pending,
        .ready = arm_task_axis_active(ARM_JOINT_ROLL3) &&
                 arm_task_axis_active(ARM_JOINT_GRIP) &&
                 roll->state == 2U && grip->state == 2U,
    };
    ArmGripperRequest_t local_request;
    const ArmGripperRequest_t *request = input->gripper_request_update ? &input->gripper_request : NULL;
    if (input->application_control && (!g_arm_application.accepted || g_arm_application.motor_debug)) { request = NULL; }
    if (!request && host.phase == HOST_ACTIVE && !g_arm_application.timed_reference &&
        input->gripper_lease_valid && host.opening >= 0.0f &&
        (!host.have_opening || host.opening != host.opening_last))
    {
        local_request = (ArmGripperRequest_t){.id=host.id, .action=ARM_GRIPPER_OPENING, .value=host.opening};
        request = &local_request;
        host.opening_last = host.opening;
        host.have_opening = true;
    }

    const bool direct_pair = !input->application_control && (input->target_update_mask & 0xC0U) != 0U;
    const bool zero_pair = (input->zero_request_mask & 0xC0U) != 0U;
    if (direct_pair || zero_pair)
    {
        /* 原始调试直控退出联动。只有确认发送电机标零后，闭合基准才失效。 */
        ArmGripper_CancelMotion(&g_arm_task.gripper, FAULT_NONE);
    }
    bool local_permission = input->enabled && !input->freeze_targets;
    bool start_home = local_permission && input->gripper_home_start && !g_arm_local_gripper_home;
    ArmGripper_t *gripper = &g_arm_task.gripper;
    const bool calibrated_pair = !start_home && !gripper->home_sequence &&
        (arm_task_torque_sources(g_arm_torque.mode) & ARM_SOURCE_PD) != 0U &&
        gripper->view.homed && !direct_pair && !zero_pair &&
        pair.valid && pair.ready && isfinite(gripper->view.closed_coordinate_rad) &&
        isfinite(gripper->travel_rad) && gripper->travel_rad != 0.0f &&
        arm_task_feedback_status(ARM_JOINT_ROLL3, now_ms) == FAULT_NONE &&
        arm_task_feedback_status(ARM_JOINT_GRIP, now_ms) == FAULT_NONE;
    const bool timed_pair = local_permission && calibrated_pair && g_arm_application.timed_reference;
    const bool remote_allowed = local_permission && calibrated_pair &&
        !g_arm_application.timed_reference && request == NULL;
    const bool hold_allowed = local_permission && calibrated_pair && !g_arm_application.timed_reference &&
        (g_arm_hand_guiding.active || !g_arm_application.motor_debug);
    if (!remote_allowed) { g_arm_remote_gripper = false; }
    const float stick = isfinite(input->gripper_stick) ? input->gripper_stick : 0.0f;
    const bool remote_increment = remote_allowed && stick != 0.0f;
    g_arm_hand_guiding.wrist_coupled = g_arm_hand_guiding.active && hold_allowed && gripper->view.active;
    if (g_arm_hand_guiding.wrist_coupled)
    {
        /* 手扶只移动 Roll3，沿用夹爪联动坐标，防止手转腕部时改变目标开度。 */
        gripper->view.roll_target_rad = arm_task_hand_target(ARM_JOINT_ROLL3,
            gripper->view.roll_target_rad, hand_dt, true);
        gripper->goal_roll_rad = gripper->view.roll_target_rad;
        gripper->roll_velocity_rad_s = 0.0f;
        gripper->timed_roll = false;
        if (!g_arm_remote_gripper && !remote_increment)
        {
            gripper->goal_coordinate_rad = gripper->coordinate_target_rad;
            gripper->coordinate_velocity_rad_s = 0.0f;
            gripper->view.phase = ARM_GRIPPER_DONE;
        }
    }
    bool local_request_selected = arm_task_select_local_gripper(&local_request, start_home,
        request != NULL, remote_increment, &pair);
    const bool restore_hold = hold_allowed && !gripper->view.active && request == NULL &&
        !local_request_selected &&
        FaultCode_Check(gripper->view.fault_code) != FAULT_CHECK_QUEUE &&
        FaultCode_Check(gripper->view.fault_code) != FAULT_CHECK_POSITION;
    if (restore_hold)
    {
        /* 失能期间可能被手动转动。联动从当前实测腕角和开合坐标起步。 */
        local_request = (ArmGripperRequest_t){.action = ARM_GRIPPER_ROLL};
        local_request_selected = true;
    }
    if (local_request_selected) { request = &local_request; }
    if (request != NULL && !start_home && (input->application_control || local_request_selected))
    {
        if (!local_request_selected) { local_request = *request; }
        arm_task_prepare_gripper_target(&local_request, local_request_selected, &pair, stick, now_ms);
        request = &local_request;
    }
    bool pose_roll = g_arm_local_pose.running && g_arm_local_pose.roll_requested;
    bool local_gripper = g_arm_local_gripper_home || g_arm_remote_gripper || pose_roll || restore_hold;
    const uint32_t opening_elapsed_ms = gripper->time_initialized ? now_ms - gripper->last_time_ms : 0U;
    ArmGripper_Step(&g_arm_task.gripper, request, &pair,
        input->enabled && (local_gripper || g_arm_hand_guiding.active || !g_arm_application.motor_debug),
        (local_gripper && local_permission) ||
            (input->gripper_lease_valid && !input->freeze_targets &&
                !g_arm_hand_guiding.active && (!input->application_control || g_arm_application.accepted)),
        motion_limit_enabled || pose_roll || g_arm_remote_gripper, now_ms);
    g_arm_local_gripper_home = g_arm_local_gripper_home && g_arm_task.gripper.home_sequence;
    if (request != NULL || !gripper->view.active)
    {
        g_arm_gripper_feedback_hold = restore_hold && gripper->view.active;
    }
    if (input->application_control && input->gripper_request_update && request != NULL && !local_request_selected &&
        g_arm_task.gripper.view.fault_code != FAULT_NONE)
    {
        /* 两轴动作准入失败时，整条正式请求不能部分应用到其他关节。 */
        g_arm_application.timed_reference = false;
        g_arm_application.accepted = false;
        g_arm_application.fault_code = g_arm_task.gripper.view.fault_code;
        g_arm_application.stopping = true;
    }
    g_arm_hand_guiding.wrist_coupled = g_arm_hand_guiding.active && hold_allowed && gripper->view.active;
    if (timed_pair && gripper->timed_roll)
    {
        arm_task_advance_timed_opening(gripper, pair.roll_velocity_rad_s, opening_elapsed_ms);
    }
    /* 上位机只给开度。腕轴受到外力偏转时仍使用实测腕角合成驱动目标，
     * 包括有定时腕轴参考、单独开合、减速停止和保持；归零沿用本地状态机。 */
    const bool host_opening_motion = host.epoch != 0U &&
        ((gripper->action == ARM_GRIPPER_OPENING && gripper->view.phase == ARM_GRIPPER_MOVING) ||
            gripper->view.phase == ARM_GRIPPER_STOPPING);
    g_arm_grip_follow_roll_feedback = gripper->view.active &&
        ((hold_allowed && (g_arm_hand_guiding.wrist_coupled ||
            gripper->view.phase == ARM_GRIPPER_DONE || host_opening_motion)) || timed_pair);
    arm_task_commit_gripper_targets(pair.roll_rad);
}

/** @brief Shape the application joint targets from this cycle's feedback and stop policy. */
static void arm_task_update_joint_targets(const ArmTaskCommand_t *input, float application_dt,
                                          bool recovering, bool motion_limit_enabled)
{
    uint32_t joint;
    for (joint = 0U; joint < (g_arm_application.motor_debug && !g_arm_task.gripper.view.active
        ? ARM_JOINT_COUNT : ARM_DAMIAO_MOTOR_COUNT); ++joint)
    {
        const ArmJointFeedback_t *feedback = &g_arm_task.joint_feedback[joint];
        if (!input->enabled || !feedback->valid || !arm_task_axis_active(joint))
        {
            g_arm_application.initialized[joint] = false;
            continue;
        }
        if (!g_arm_application.initialized[joint] || recovering)
        {
            g_arm_application.position[joint] = feedback->angle_rad;
            g_arm_application.goal[joint] = feedback->angle_rad;
            g_arm_application.velocity[joint] = 0.0f;
            g_arm_application.initialized[joint] = true;
        }
        if (input->application_request_update && g_arm_application.accepted && !input->application_stop &&
            (input->target_update_mask & (uint8_t)(1U << joint)) != 0U)
        {
            g_arm_application.goal[joint] = input->joint_target_rad[joint];
            g_arm_application.requested_goal[joint] = input->joint_target_rad[joint];
        }
        {
            float speed = g_arm_task.control.motion_limit[joint].speed_rad_s;
            float acceleration = g_arm_task.control.motion_limit[joint].acceleration_rad_s2;
            bool stop = g_arm_application.stopping || (g_arm_application.motor_debug &&
                (g_arm_application.target_mask & (uint8_t)(1U << joint)) == 0U);
            /* 单轴实验只继续当前所选轴；其他轴的旧终点立即作废，沿各自参数制动。
             * 制动结束后保持最后目标，不在每轮重新跟随反馈漂移。 */
            if (g_arm_application.timed_reference)
            {
                g_arm_application.position[joint] = g_arm_application.reference_position[joint];
                g_arm_application.velocity[joint] = g_arm_application.reference_velocity[joint];
            }
            else if (!motion_limit_enabled)
            {
                g_arm_application.velocity[joint] = 0.0f;
                if (!stop) { g_arm_application.position[joint] = g_arm_application.goal[joint]; }
            }
            else if (isfinite(speed) && speed > 0.0f && isfinite(acceleration) && acceleration > 0.0f)
            {
                g_arm_application.position[joint] = ArmMotion_Advance(g_arm_application.position[joint],
                    &g_arm_application.velocity[joint], g_arm_application.goal[joint],
                    speed, acceleration, application_dt, stop);
            }
            else
            {
                g_arm_application.velocity[joint] = 0.0f;
                if ((g_arm_application.target_mask & (uint8_t)(1U << joint)) != 0U)
                {
                    g_arm_application.accepted = false;
                    if (g_arm_application.fault_code == FAULT_NONE)
                    { g_arm_application.fault_code = FaultCode_Make(FAULT_MODULE_ARM, FAULT_PHASE_RUN, (uint8_t)joint, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID); }
                }
            }
            if (stop && g_arm_application.velocity[joint] == 0.0f)
            {
                /* 撤销旧终点，持续下发制动后的目标以保留位置环支撑力。 */
                g_arm_application.goal[joint] = g_arm_application.position[joint];
            }
        }
        g_arm_task.control.joint_target_rad[joint] = g_arm_application.position[joint];
    }
}

/** @brief 试验模式由 USB 租约授权，退出仅重补时在当前位置恢复闭环。 */
static void arm_task_update_torque_mode(const ArmTaskCommand_t *input, uint32_t now_ms,
                                        bool local_control, bool recovering)
{
    const bool requested = input->application_request_update && input->torque_mode_update;
    ArmTorqueMode_e previous = g_arm_torque.mode;
    ArmTorqueMode_e next = previous;
    bool custom = input->torque_mode >= ARM_TORQUE_CUSTOM_FIRST && input->torque_mode <= ARM_TORQUE_CUSTOM_LAST;
    bool allowed = (!requested || (unsigned)input->torque_mode <= ARM_TORQUE_GRAVITY_ONLY || custom) &&
        input->enabled && input->application_control && input->application_lease_valid &&
        !input->freeze_targets && !local_control && !recovering && input->zero_request_mask == 0U &&
        !input->gripper_home_start && !g_arm_task.gripper.home_sequence;
    if (allowed && (requested || previous != ARM_TORQUE_COMBINED))
    {
        for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT && allowed; ++joint)
        {
            allowed = arm_task_feedback_status(joint, now_ms) == FAULT_NONE && arm_task_axis_active(joint);
        }
    }
    /* Keep selected sources for accepted motion by the same owner; STOP restores normal hold. */
    bool accepted_motion = previous >= ARM_TORQUE_CUSTOM_FIRST && !input->application_stop &&
        g_arm_application.accepted;
    if (!allowed || (input->application_request_update && !requested && !accepted_motion) ||
        (previous >= ARM_TORQUE_CUSTOM_FIRST && g_arm_application.fault_code != FAULT_NONE))
    { next = ARM_TORQUE_COMBINED; }
    else if (requested) { next = input->torque_mode; }
    if (requested && !allowed)
    {
        g_arm_application.accepted = false;
        g_arm_application.fault_code = FaultCode_Make(FAULT_MODULE_ARM, FAULT_PHASE_START,
            FAULT_OBJECT_ALL, FAULT_CHECK_PERMISSION, FAULT_CONDITION_DENIED);
    }
    if (next == previous) { return; }

    g_arm_manual.active = false; /* Re-seed the encoder window after any change of source. */
    g_arm_torque.mode = next;
    g_arm_torque.valid = 0U;
    if (((arm_task_torque_sources(next) ^ arm_task_torque_sources(previous)) & ARM_SOURCE_PD) != 0U)
    {
        ArmGripper_CancelMotion(&g_arm_task.gripper, FAULT_NONE);
        for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        {
            bool valid = g_arm_task.joint_feedback[joint].valid &&
                isfinite(g_arm_task.joint_feedback[joint].angle_rad);
            g_arm_application.initialized[joint] = valid && input->enabled;
            g_arm_application.velocity[joint] = 0.0f;
            if (valid)
            {
                const float angle = g_arm_task.joint_feedback[joint].angle_rad;
                g_arm_application.position[joint] = angle;
                g_arm_application.goal[joint] = angle;
                g_arm_task.control.joint_target_rad[joint] = angle;
            }
        }
    }
}

/** Select measured-motion assistance after mode and gripper ownership are resolved. */
static void arm_task_apply_hand_assist(const ArmTaskCommand_t *input, uint32_t now_ms,
    bool local_allowed, bool local_selected, bool recovering)
{
    /* Every enabled source uses measured motion while no timed trajectory is active.
     * Local controls have their own permission; a lost external lease cannot power a retiring command. */
    unsigned int sources = arm_task_torque_sources(g_arm_torque.mode);
    bool local_motion = !input->application_control || local_selected ||
        g_arm_remote_gripper || g_arm_local_gripper_home ||
        (input->application_session == 0U && g_arm_application.request_id == 0U);
    bool application_motion = input->application_lease_valid && g_arm_application.fault_code == FAULT_NONE;
    if (application_motion && g_arm_application.stopping && g_arm_torque.mode == ARM_TORQUE_COMBINED)
    {
        /* During a commanded stop the position interpolator owns braking. An ordinary hold may be pushed. */
        for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        {
            if (g_arm_application.initialized[joint] && g_arm_application.velocity[joint] != 0.0f)
            { application_motion = false; break; }
        }
    }
    arm_task_update_hand_assist(local_allowed && (local_motion || application_motion) && !recovering &&
        !g_arm_application.timed_reference && input->zero_request_mask == 0U &&
        (sources & (ARM_SOURCE_FRICTION | ARM_SOURCE_INERTIA)) != 0U, now_ms);
}

/** Apply the owner's commands, send due frames, and report feedback for one drive. */
static void arm_task_output_joint(uint32_t joint, const ArmTaskCommand_t *input, uint32_t now_ms,
    bool management_due, bool motion_due, float gravity_nm)
{
    uint8_t bit = (uint8_t)(1U << joint);

    /* 只消费明确提交的字段，保留未更新轴及既有 Keil 直接调参行为。 */
    if (!input->application_control && !input->freeze_targets && ((input->target_update_mask & bit) != 0U))
    {
        g_arm_task.control.joint_target_rad[joint] = input->joint_target_rad[joint];
    }
    if ((input->kp_update_mask & bit) != 0U)
    {
        g_arm_task.control.joint_pid[joint].kp = input->kp[joint];
    }
    if ((input->kd_update_mask & bit) != 0U)
    {
        g_arm_task.control.joint_pid[joint].kd = input->kd[joint];
    }
    {
        ArmTaskCommand_t permission = *input;
        /* 状态机已将通信/遥控冻结转换成减速目标，不再冻结为上次目标。 */
        if (input->application_control || (joint >= ARM_JOINT_ROLL3 && g_arm_task.gripper.view.active))
        { permission.freeze_targets = false; }
        g_arm_task.motor_error[joint] = arm_task_control_joint(joint, &permission, now_ms,
            management_due, motion_due, gravity_nm);
        if (joint >= ARM_JOINT_ROLL3 && g_arm_task.gripper.view.active)
        {
            if (FaultCode_Check(g_arm_task.motor_error[joint]) == FAULT_CHECK_QUEUE)
            {
                if (g_arm_motion_schedule[joint].pair_send_failures < ARM_PAIR_SEND_FAILURE_LIMIT)
                { ++g_arm_motion_schedule[joint].pair_send_failures; }
                if (g_arm_motion_schedule[joint].pair_send_failures >= ARM_PAIR_SEND_FAILURE_LIMIT)
                { ArmGripper_CancelMotion(&g_arm_task.gripper,
                    FaultCode_Make(FAULT_MODULE_CAN, FAULT_PHASE_RUN, (uint8_t)joint, FAULT_CHECK_QUEUE, FAULT_CONDITION_FAILED)); }
            }
            else if (g_arm_task.motor_error[joint] == FAULT_NONE && motion_due &&
                     permission.enabled && arm_task_axis_active(joint))
            {
                /* 仅实际成功发送运控帧才清零，未到发送周期不视为恢复。 */
                g_arm_motion_schedule[joint].pair_send_failures = 0U;
            }
        }
    }
    if ((input->zero_request_mask & bit) != 0U)
    {
        bool sent;

        /* 标零作为本轴本周期最后一帧；沿用现有模式、使能和目标策略。 */
        if (joint < ARM_DAMIAO_MOTOR_COUNT)
        {
            const DM_Motor_Info_t *motor = &g_arm_task.damiao_motor[joint];
            sent = DM_Save_Motor_Zero(g_arm_dm_bus[joint],
                (uint16_t)motor->ID_Set.TxIdentifier, (uint16_t)motor->Mode, 0U) == 0U;
        }
        else
        {
            sent = RS05_Motor_SetZero(&hfdcan2,
                &g_arm_task.rs05_motor[joint - ARM_JOINT_ROLL3]) == RS05_MOTOR_OK;
            if (sent)
            {
                ArmGripper_Invalidate(&g_arm_task.gripper, FAULT_NONE);
                g_arm_task.rs05_motor[joint - ARM_JOINT_ROLL3].continuous.initialized = false;
            }
        }
        if (!sent)
        {
            g_arm_task.motor_error[joint] =
                FaultCode_Make(FAULT_MODULE_CAN, FAULT_PHASE_SEND, (uint8_t)joint, FAULT_CHECK_CALIBRATION, FAULT_CONDITION_FAILED);
        }
    }
    /* Report changes only; idle feedback loss and CAN retries cannot flood telemetry. */
    if (g_arm_task.motor_error[joint] != g_arm_snapshots[g_arm_published_index].motor_error[joint])
    {
        ArmFaultSystem_Report(0U, 0U, g_arm_task.motor_error[joint]);
    }
}

/** @brief 两驱动共轴力矩取较紧的上一拍余量，避免附加量改变夹持力。 */
static void arm_task_bound_wrist_effort(void)
{
    for (unsigned i = ARM_JOINT_ROLL3; i <= ARM_JOINT_GRIP; ++i)
    {
        const ArmTransmission_t *t = &g_arm_transmission[i];
        const float scale = t->reversed ? -t->ratio : t->ratio;
        float motor = 0.5f * host.extra_joint_nm[ARM_JOINT_ROLL3] / scale;
        float budgeted = fminf(fmaxf(motor, fminf(0.0f, -tcp_cap[i] - host.base_motor_nm[i])),
            fmaxf(0.0f, tcp_cap[i] - host.base_motor_nm[i]));
        if (budgeted != motor) { host.limited_mask |= 0xC0U; }
        host.extra_joint_nm[ARM_JOINT_ROLL3] = 2.0f * scale * budgeted;
    }
}

/** Apply only a new or still fresh sample from the same physical selection.
 * A timeout removes supplemental torque while normal position hold remains responsible. */
static void arm_task_host_load(const ArmTaskCommand_t *in, uint32_t now)
{
    if (host.epoch != in->tcp_epoch || host.session != in->application_session)
    {
        memset(&host, 0, sizeof(host));
        host.epoch = in->tcp_epoch;
        host.session = in->application_session;
    }
    if (!host.epoch) { return; }
    host.phase = HOST_WAIT;
    host.position_pid = false;
    bool ready = in->enabled && !in->freeze_targets && g_arm_task.gripper.view.homed &&
        !(in->application_request_update && in->application_stop);
    for (unsigned i = 0; ready && i < 8U; ++i)
    {
        ready = arm_task_feedback_status(i, now) == FAULT_NONE && arm_task_axis_active(i) &&
            g_arm_task.motor_link_state[i] == ARM_MOTOR_LINK_ENABLED;
    }
    if (!ready || !in->host_load_id || in->host_load_epoch != host.epoch ||
        arm_task_feedback_sample_ms - in->host_load_stamp > ARM_USB_HOST_LOAD_TTL_MS)
    {
        host.id = 0U;
        host.sent_mask = host.limited_mask = 0U;
        return;
    }
    host.phase = HOST_ACTIVE;
    host.position_pid = in->host_load_revision == ARM_USB_HOST_LOAD_POSITION_PID;
    host.opening = in->host_opening;
    if (in->host_load_id != host.id)
    {
        host.id = in->host_load_id;
        host.source_ms = in->host_load_stamp;
        host.sent_mask = host.limited_mask = 0U;
    }
    if (host.position_pid) { return; }
    for (unsigned i = 0; i < 7U; ++i)
    {
        /* Use the same physical speed and position limits as the original controller.
         * Supplemental torque must not push farther out at a boundary. */
        const ArmTransmission_t *t = &g_arm_transmission[i];
        const ArmJointFeedback_t *fb = &g_arm_task.joint_feedback[i];
        const float extra = in->host_load_nm[i];
        const float speed_limit = g_arm_task.control.motion_limit[i].speed_rad_s;
        const bool outward = (extra > 0.0f && (fb->angle_rad >= t->control_max_rad || fb->velocity_rad_s >= speed_limit)) ||
            (extra < 0.0f && (fb->angle_rad <= t->control_min_rad || fb->velocity_rad_s <= -speed_limit));
        host.extra_joint_nm[i] = outward ? 0.0f : extra;
        if (outward) { host.limited_mask |= i == ARM_JOINT_ROLL3 ? 0xC0U : (uint8_t)(1U << i); }
    }
    arm_task_bound_wrist_effort();
}

/**
 * @brief 用公共位置式 PID 计算 I 项，单位为对应电机侧 N·m。
 * @note 积分幅值限于额定力矩减去实测电机力矩的绝对值。达到额定值就清空 I，
 *       余量恢复后从零重新积分，过载期间不累积。
 *       轴触及位置/速度边界时撤销向外的积分；断流、撤权或旧反馈清空积分。
 */
static void arm_task_position_pid(const ArmTaskCommand_t *input, bool recovering,
                                  const bool motion_due[ARM_JOINT_COUNT])
{
    const bool permitted = host.phase == HOST_ACTIVE && host.position_pid && input->application_lease_valid &&
        !recovering && !g_arm_application.motor_debug && !g_arm_task.gripper.home_sequence &&
        input->zero_request_mask == 0U && (arm_task_torque_sources(g_arm_torque.mode) & ARM_SOURCE_PD) != 0U &&
        (g_arm_application.timed_reference || g_arm_application.completed);
    const ArmJointFeedback_t *grip = &g_arm_task.motor_feedback[ARM_JOINT_GRIP];

    for (unsigned i = 0U; i < ARM_JOINT_GRIP; ++i)
    {
        const uint8_t bit = (uint8_t)(1U << i);
        const bool seeded = (g_arm_position_pid.seeded_mask & bit) != 0U;
        const ArmJointFeedback_t *motor = &g_arm_task.motor_feedback[i];
        PidController_t *pid = &g_arm_task.control.joint_pid[i];
        if (!permitted ||
            (uint32_t)(arm_task_feedback_sample_ms - motor->received_time_ms) > ARM_MAX_CONTROL_GAP_MS ||
            (i == ARM_JOINT_ROLL3 &&
             (uint32_t)(arm_task_feedback_sample_ms - grip->received_time_ms) > ARM_MAX_CONTROL_GAP_MS))
        {
            if (seeded) { (void)pid_reset(pid); }
            g_arm_position_pid.seeded_mask &= (uint8_t)~bit;
            continue;
        }
        if (!motion_due[i] || (seeded && motor->sequence == g_arm_position_pid.sequence[i])) { continue; }

        const uint32_t elapsed_ms = motor->received_time_ms - g_arm_position_pid.time_ms[i];
        g_arm_position_pid.seeded_mask |= bit;
        g_arm_position_pid.sequence[i] = motor->sequence;
        g_arm_position_pid.time_ms[i] = motor->received_time_ms;
        if (!seeded || elapsed_ms > ARM_MAX_CONTROL_GAP_MS)
        {
            (void)pid_reset(pid);
            continue;
        }
        if (elapsed_ms == 0U) { continue; }

        const ArmTransmission_t *transmission = &g_arm_transmission[i];
        const float scale = transmission->reversed ? -transmission->ratio : transmission->ratio;

        const float *rated = g_arm_task.control.rated_motor_torque_nm;
        float limit = fmaxf(0.0f, rated[i] - fabsf(motor->torque_nm));
        const uint8_t limited_mask = i == ARM_JOINT_ROLL3 ? 0xC0U : bit;
        if (i == ARM_JOINT_ROLL3)
        {
            /* 两台电机平分关节侧积分力矩。把各自余量折算为共轴 PID 的电机侧上限。 */
            const float grip_limit = fmaxf(0.0f, rated[ARM_JOINT_GRIP] - fabsf(grip->torque_nm));
            limit = 2.0f * fminf(limit, grip_limit * g_arm_transmission[ARM_JOINT_GRIP].ratio / transmission->ratio);
        }

        if (pid_set_integral_limit(pid, limit) != PID_STATUS_OK || limit == 0.0f)
        {
            (void)pid_reset(pid);
            host.limited_mask |= limited_mask;
            continue;
        }

        const ArmJointFeedback_t *joint = &g_arm_task.joint_feedback[i];
        float integral;
        if (pid_compute(pid, g_arm_task.control.joint_target_rad[i] * scale, joint->angle_rad * scale,
                        (float)elapsed_ms * 0.001f, &integral) != PID_STATUS_OK)
        {
            (void)pid_reset(pid);
            continue;
        }

        const float speed_limit = g_arm_task.control.motion_limit[i].speed_rad_s;
        const float joint_integral = integral * scale;
        if ((joint_integral > 0.0f && (joint->angle_rad >= transmission->control_max_rad || joint->velocity_rad_s >= speed_limit)) ||
            (joint_integral < 0.0f && (joint->angle_rad <= transmission->control_min_rad || joint->velocity_rad_s <= -speed_limit)))
        { (void)pid_reset(pid); }
        else if (fabsf(integral) >= limit)
        { host.limited_mask |= limited_mask; }
    }
}

static void arm_task_control_step(const ArmTaskCommand_t *input, uint32_t now_ms)
{
    uint32_t joint;
    bool recovering = false;
    bool any_error = false;
    bool motion_limit_enabled = g_arm_task.control.motion_limit_enabled;
    bool motion_due[ARM_JOINT_COUNT];
    float gravity_joint_nm[ARM_JOINT_COUNT] = {0.0f};
    bool management_due = !g_arm_management_started ||
        (input->enabled != g_arm_previous_enabled) ||
        ((uint32_t)(now_ms - g_arm_management_time_ms) >= ARM_MANAGEMENT_PERIOD_MS);

    g_arm_previous_enabled = input->enabled;
    if (!input->enabled) { g_arm_torque.valid = 0U; }
    if (management_due)
    {
        g_arm_management_started = true;
        g_arm_management_time_ms = now_ms;
    }
    float application_dt = 0.0f;
    float hand_dt = 0.0f;
    bool local_allowed = input->enabled && !input->freeze_targets;
    if (host.epoch != input->tcp_epoch ||
        (input->tcp_epoch != 0U && host.session != input->application_session))
    {
        /* 握手切换只保留标定。联动解除，由下方状态机从本次两轴反馈恢复开度。 */
        if (!g_arm_task.gripper.home_sequence) { ArmGripper_CancelMotion(&g_arm_task.gripper, FAULT_NONE); }
        g_arm_application.timed_reference = false;
        g_arm_application.accepted = false;
        g_arm_application.stopping = true;
    }
    ArmLocalPose_e pose = local_allowed && input->local_pose < ARM_LOCAL_POSE_COUNT
        ? input->local_pose : ARM_LOCAL_POSE_NONE;
    if (pose != g_arm_local_pose.pose && !input->local_pose_start)
    {
        /* 失能已清掉执行中的姿态，残留的选择不能在使能后启动动作。 */
        pose = ARM_LOCAL_POSE_NONE;
    }
    bool hand_guiding = input->hand_guiding && local_allowed && pose == ARM_LOCAL_POSE_NONE;
    float pose_dt = arm_task_prepare_local_pose(pose, input->local_pose_start, now_ms, motion_limit_enabled);
    if (hand_guiding || pose != ARM_LOCAL_POSE_NONE)
    {
        if (hand_guiding)
        {
            uint32_t elapsed_ms = g_arm_hand_guiding.active
                ? (uint32_t)(now_ms - g_arm_hand_guiding.time_ms) : 0U;
            recovering = elapsed_ms > ARM_MAX_CONTROL_GAP_MS;
            if (!g_arm_hand_guiding.active || recovering)
            {
                memset(g_arm_hand_guiding.joint, 0, sizeof(g_arm_hand_guiding.joint));
            }
            g_arm_hand_guiding.time_ms = now_ms;
            hand_dt = recovering ? 0.0f : (float)elapsed_ms * 0.001f;
        }
        /* 本地接管后撤销上位机旧轨迹，交还时从本地保持目标重新起步。 */
        g_arm_application.time_initialized = false;
        g_arm_application.timed_reference = false;
        g_arm_application.accepted = false;
        g_arm_application.stopping = true;
    }
    else
    {
        application_dt = arm_task_update_application(input, now_ms, motion_limit_enabled, &recovering);
    }
    g_arm_hand_guiding.active = hand_guiding;
    arm_task_update_torque_mode(input, now_ms, hand_guiding || pose != ARM_LOCAL_POSE_NONE, recovering);
    arm_task_host_load(input, now_ms);
    arm_task_update_gripper(input, motion_limit_enabled, now_ms, hand_dt);
    arm_task_apply_hand_assist(input, now_ms, local_allowed && !input->tcp_epoch,
        hand_guiding || pose != ARM_LOCAL_POSE_NONE, recovering);
    if (hand_guiding || pose != ARM_LOCAL_POSE_NONE)
    {
        for (joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        {
            if (arm_task_feedback_status(joint, now_ms) != FAULT_NONE || !arm_task_axis_active(joint))
            {
                memset(&g_arm_hand_guiding.joint[joint], 0, sizeof(g_arm_hand_guiding.joint[joint]));
                g_arm_application.initialized[joint] = false;
                continue;
            }
            float target = g_arm_task.control.joint_target_rad[joint];
            if (hand_guiding && (joint < ARM_JOINT_ROLL3 || !g_arm_task.gripper.view.active))
            {
                /* 无有效联动时腕部两电机各自保持，拖动不会引入开合命令。 */
                target = arm_task_hand_target(joint, target, hand_dt, joint < ARM_JOINT_ROLL3);
                g_arm_task.control.joint_target_rad[joint] = target;
            }
            if (g_arm_local_pose.running && joint < ARM_JOINT_ROLL3)
            {
                target = ArmMotion_Advance(target, &g_arm_application.velocity[joint],
                    g_arm_local_poses[pose].joint_rad[joint], g_arm_local_poses[pose].speed_rad_s,
                    g_arm_local_poses[pose].acceleration_rad_s2, pose_dt, false);
                g_arm_task.control.joint_target_rad[joint] = target;
            }
            else { g_arm_application.velocity[joint] = 0.0f; }
            g_arm_application.position[joint] = target;
            g_arm_application.goal[joint] = target;
            g_arm_application.initialized[joint] = true;
        }
    }
    else if (input->application_control)
    {
        arm_task_update_joint_targets(input, application_dt, recovering, motion_limit_enabled);
    }
    arm_task_plan_motion(now_ms, motion_due);
    arm_task_position_pid(input, recovering, motion_due);
    float gravity_dt = hand_guiding ? hand_dt : application_dt;
    if (pose != ARM_LOCAL_POSE_NONE) { gravity_dt = pose_dt; }
    /* 调试输入没有应用轨迹时钟；失联保持每个 ArmTask 周期最多推进一拍重补斜坡。 */
    if (input->freeze_targets && !input->application_control) { gravity_dt = 0.001f * (float)ARM_TASK_PERIOD_MS; }
    arm_task_gravity_feedforward(input, now_ms, gravity_dt, recovering, gravity_joint_nm);
    for (joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        arm_task_output_joint(joint, input, now_ms, management_due, motion_due[joint], gravity_joint_nm[joint]);
        any_error = any_error || (g_arm_task.motor_error[joint] != FAULT_NONE);
    }
    if (!g_arm_task.gripper.view.active)
    {
        g_arm_motion_schedule[ARM_JOINT_ROLL3].pair_send_failures = 0U;
        g_arm_motion_schedule[ARM_JOINT_GRIP].pair_send_failures = 0U;
    }
    arm_task_finish_cycle(input, now_ms);

    if (any_error != g_arm_motor_fault_reported)
    {
        (void)LedSystem_SetFault(LED_SYSTEM_FAULT_ARM_MOTOR_ERROR, any_error);
        g_arm_motor_fault_reported = any_error;
    }
}
/* END 电机未装齐阶段的独立调试策略。 */

#if defined(__ARM_ARCH_7EM__)
/* Keil Watch, one complete active task iteration including preemption and CAN submission.
 * Unsigned CYCCNT subtraction handles wrap; maxima and deadline misses accumulate from boot. */
static volatile struct {
    uint32_t samples, last_cycles, max_cycles, max_period_cycles, deadline_misses;
} g_arm_tcp_timing;
#endif

void ArmTask_Run(void)
{
    TickType_t wake_time = xTaskGetTickCount();
    ArmTaskCommand_t input;
    uint32_t now_ms;
#if defined(__ARM_ARCH_7EM__)
    uint32_t previous_start=0;
    bool prior_active=false;
#endif

    for (;;)
    {
#if defined(__ARM_ARCH_7EM__)
        uint32_t start=DWT->CYCCNT;
#endif
        arm_task_read_command(&input);
        now_ms = arm_task_snapshot_feedback();
        arm_task_control_step(&input, now_ms);
#if defined(__ARM_ARCH_7EM__)
        bool measure_tick=prior_active || host.phase==HOST_ACTIVE;
        if (measure_tick) {
            uint32_t elapsed=DWT->CYCCNT-start;
            uint32_t period=start-previous_start;
            ++g_arm_tcp_timing.samples;
            g_arm_tcp_timing.last_cycles=elapsed;
            if (elapsed>g_arm_tcp_timing.max_cycles) {g_arm_tcp_timing.max_cycles=elapsed;}
            if (prior_active && period>g_arm_tcp_timing.max_period_cycles) {g_arm_tcp_timing.max_period_cycles=period;}
        }
        prior_active=host.phase==HOST_ACTIVE;
        previous_start=start;
#endif
        /* Avoid running missed control cycles back-to-back after a scheduling gap. */
        if (xTaskDelayUntil(&wake_time, pdMS_TO_TICKS(ARM_TASK_PERIOD_MS)) == pdFALSE)
        {
#if defined(__ARM_ARCH_7EM__)
            if (measure_tick) {++g_arm_tcp_timing.deadline_misses;}
#endif
            wake_time = xTaskGetTickCount();
            (void)xTaskDelayUntil(&wake_time, pdMS_TO_TICKS(ARM_TASK_PERIOD_MS));
        }
    }
}
