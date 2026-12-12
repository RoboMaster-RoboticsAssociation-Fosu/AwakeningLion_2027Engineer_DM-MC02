/**
 * @file arm_usb_messages.h
 * @brief Pi 与从臂的八轴 USB 业务载荷；复用 BoardLink 的流组帧与 CRC。
 * @note 所有 float 均为 IEEE-754 binary32、小端；不直接传输结构体内存。
 *       轴顺序：Yaw、Pitch1、Roll1、Pitch2、Roll2、Pitch3、Roll3、夹爪。
 */
#ifndef ARM_USB_MESSAGES_H
#define ARM_USB_MESSAGES_H

#include "board_link_protocol.h"
#include "../Fault/fault_code.h"

#define ARM_USB_JOINT_COUNT 8U
#define ARM_USB_COMMAND_BYTES 32U
#define ARM_USB_FEEDBACK_BYTES 97U
#define ARM_USB_FEEDBACK_FRAME_BYTES (BOARD_LINK_HEADER_BYTES + ARM_USB_FEEDBACK_BYTES + 2U)
#define ARM_USB_CONTROL_BYTES 42U
/* Seven signed joint efforts in 5 mNm units plus optional jaw opening (0..10000). */
#define ARM_USB_EFFORT_BYTES 38U
#define ARM_USB_HOST_LOAD_STATE_BYTES 78U
#define ARM_USB_HOST_LOAD_TTL_MS 35U
#define ARM_USB_HOST_LOAD_POSITION_PID 2U /* action 13 revision: opening and H7 PID. */
#define ARM_USB_HOST_LOAD_PHASE 0x80U /* Bit 7 of compact state phase advertises closed-loop host control. */
/* Optional seven 5 mNm contact additions; baseline is independently executable. */
#define ARM_USB_CONTACT_EFFORT_BYTES (ARM_USB_EFFORT_BYTES + 14U)
#define ARM_USB_WIRED_SAMPLE_MS 5U
#define ARM_USB_WIRED_STATE_BYTES 86U
#define ARM_USB_EFFORT_TTL_MS 150U
#define ARM_USB_CARTESIAN_BYTES 130U
#define ARM_USB_CARTESIAN_STATE_BYTES 88U
#define ARM_USB_MOTION_TRIP_BYTES 26U
#define ARM_USB_HOME_CONTROL_BYTES 78U
#define ARM_USB_TIMED_CONTROL_BYTES 74U
/* 能力位与临时归零诊断共用旧帧中的保留高位，旧读取端仍可解析。 */
/* A compact stream uses blocks of 16; each delta refers directly to the block origin. */
#define ARM_USB_STREAM_CAPABILITY (1UL << 30U)
#define ARM_USB_STREAM_BLOCK 16U
#define ARM_USB_STREAM_VALUES 56U
#define ARM_USB_STREAM_PREFIX 16U
#define ARM_USB_STREAM_LEASE_MS 200U
#define ARM_USB_TIMED_REFERENCE_CAPABILITY (1UL << 31U)
#define ARM_USB_REMOTE_BYTES 31U
#define ARM_USB_DIAGNOSTICS_BYTES 193U
#define ARM_USB_FAULT_BYTES 16U
#define ARM_USB_DYNAMICS_BYTES 73U
#define ARM_USB_DYNAMICS_FRAME_BYTES (BOARD_LINK_HEADER_BYTES + ARM_USB_DYNAMICS_BYTES + 2U)
#define ARM_USB_TORQUE_BYTES 106U
#define ARM_USB_TORQUE_FRAME_BYTES (BOARD_LINK_HEADER_BYTES + ARM_USB_TORQUE_BYTES + 2U)
#define ARM_USB_FAULT_FRAME_BYTES (BOARD_LINK_HEADER_BYTES + ARM_USB_FAULT_BYTES + 2U)
#define ARM_USB_DIAGNOSTICS_FRAME_BYTES (BOARD_LINK_HEADER_BYTES + ARM_USB_DIAGNOSTICS_BYTES + 2U)

/** @brief 类型只区分业务；USB 与 USART10 使用独立解析实例。 */
typedef enum
{
    ARM_USB_MESSAGE_COMMAND = 0x10,
    ARM_USB_MESSAGE_FEEDBACK = 0x11,
    ARM_USB_MESSAGE_CONTROL = 0x20,
    ARM_USB_MESSAGE_DIAGNOSTICS = 0x21,
    ARM_USB_MESSAGE_FAULT = 0x22,
    ARM_USB_MESSAGE_TORQUE = 0x23,
    ARM_USB_MESSAGE_DYNAMICS = 0x24,
    ARM_USB_MESSAGE_SELECTED_TORQUE = 0x25, /* 0x23 layout with explicit source selection in byte 8. */
    ARM_USB_MESSAGE_POINT = 0x26,
    ARM_USB_MESSAGE_DELTA = 0x27,
    ARM_USB_MESSAGE_PROGRESS = 0x28,
    ARM_USB_MESSAGE_CARTESIAN = 0x29,
    ARM_USB_MESSAGE_MOTION_TRIP = 0x2C,
    ARM_USB_MESSAGE_WIRED_STATE = 0x2D,
    ARM_USB_MESSAGE_HOST_LOAD_STATE = 0x2E,
    ARM_USB_MESSAGE_REMOTE = 0x30
} ArmUsbMessage_e;

/** Wire layout: session, segment, index, trajectory time, then 14 float32 words or XOR data. */
typedef struct
{
    uint32_t session, segment, index, time_ms;
    uint8_t values[ARM_USB_STREAM_VALUES];
} ArmUsbPoint_t;

typedef enum
{
    ARM_USB_STREAM_WAITING = 0, ARM_USB_STREAM_RUNNING = 1, ARM_USB_STREAM_CLOSED = 2
} ArmUsbStreamPhase_e;

/** @brief 正式控制动作；旧 0x10 仍仅用于已有通信测试，不接入电机动作。 */
typedef enum
{
    ARM_USB_CONTROL_TARGET = 0,
    ARM_USB_CONTROL_STOP,
    ARM_USB_CONTROL_JOG,
    ARM_USB_CONTROL_CAPTURE_CLOSED,
    ARM_USB_CONTROL_CAPTURE_OPEN, /* 预留旧编号，不接受该动作。 */
    ARM_USB_CONTROL_HOME,
    ARM_USB_CONTROL_SET_ZERO, /* target_mask 为电机标零位，不是目标更新。 */
    ARM_USB_CONTROL_DRIVE_TARGET, /* 七轴关节角 + grip控制侧驱动角；仍为机构联动。 */
    ARM_USB_CONTROL_MOTOR_TARGET, /* 单个电机控制侧驱动角；value为rad，禁止Roll3/grip联动。 */
    ARM_USB_CONTROL_TIMED_REFERENCE = 9, /* 七轴 q/dq 和轨迹相对时间，保持夹爪开度。 */
    ARM_USB_CONTROL_TORQUE_MODE = 10,
    ARM_USB_CONTROL_EFFORT = 12,
    ARM_USB_CONTROL_HOST_LOAD = 13, /* Independent grant-bound supplemental torque; never extends a trajectory lease. */
    ARM_USB_CONTROL_CARTESIAN = 11 /* Absolute base-frame pose, twist and gains. */
} ArmUsbControlAction_e;

/** @brief 新会话必须先 STOP；序号保证流新鲜，request_id 防止重复执行用户动作。 */
typedef struct
{
    uint32_t session;
    uint32_t request_id;
    uint8_t action;
    uint8_t target_mask;           /* TARGET/DRIVE_TARGET: bit0..6关节角、bit7开度/驱动角；SET_ZERO:单电机。 */
    uint32_t cart_epoch, cart_stamp, cart_revision;
    float cart[27]; /* p, xyzw, twist, K, D, payload kg and opening. */
    float joint_rad[7];
    float joint_velocity_rad_s[7]; /* TIMED_REFERENCE：关节控制侧 rad/s。 */
    uint32_t trajectory_time_ms; /* 开始帧为 0，其后递增。 */
    bool home_parameters_present; /* HOME 扩展参数随本次动作原子提交。 */
    float home_parameters[7];
    uint32_t home_contact_duration_ms;
    uint32_t home_timeout_ms;
    float value;                  /* MOTOR_TARGET: 单电机控制侧rad；TARGET: 开度；DRIVE_TARGET: grip控制侧rad；JOG: 开向为正的行程rad。 */
} ArmUsbControl_t;

/** @brief 单帧最小运行反馈：控制坐标、实际目标、夹爪标定/观测及故障/遥控状态。 */
typedef struct
{
    uint32_t time_ms;
    uint32_t session;
    uint32_t applied_request_id;
    uint8_t phase;
    uint8_t flags; /* enabled/lease/homed/active/grip反馈有效/accepted/completed/home_configured。 */
    uint8_t valid_mask;
    float position[8]; /* 七轴控制侧rad，第8项Opening 0~1。 */
    float applied_target[8];
    float grip_drive_rad; /* 夹爪电机控制侧角度，供单电机反馈和目标填充。 */
    float grip_drive_target_rad;
    float closed_coordinate_rad;
    uint8_t motor_link[8];
    uint8_t motor_fault_mask;
    uint32_t remote_generation;
    uint8_t remote_source;
    bool physical_live;
    bool web_live;
    bool rearm_required;
    /* 临时归零诊断；接触判断故障定位后连同协议扩展移除。 */
    float home_closing_torque_nm;
    float home_relative_speed_rad_s;
    uint32_t home_contact_elapsed_ms;
    uint32_t home_contact_flags;
    /* 关节控制侧速度和反馈力矩。末位为丝杆驱动轴，开度不参与力矩换算。 */
    float velocity_rad_s[ARM_USB_JOINT_COUNT];
    float feedback_torque_nm[ARM_USB_JOINT_COUNT];
    uint8_t motion_feedback_mask; /* 独立于 Opening 有效位；未置位写入 NaN。 */
} ArmUsbDiagnostics_t;

/** @brief 网页遥控：USB会话和浏览器会话分别标识，重复输入序号不续租。 */
typedef struct
{
    uint32_t session;
    uint32_t controller;
    uint32_t sequence;
    bool active;
    uint8_t dbus[18];
} ArmUsbRemote_t;

/** @brief 旧0x10通信测试的八个角度；只存储，不作为正式控制输入。 */
typedef struct
{
    float target_angle_rad[ARM_USB_JOINT_COUNT]; /* rad */
} ArmUsbCommand_t;

/** @brief 无效观测允许 NaN；只有 load_valid_mask 置位的力矩可用于力反馈。 */
typedef struct
{
    float angle_rad[ARM_USB_JOINT_COUNT];       /* rad */
    float velocity_rad_s[ARM_USB_JOINT_COUNT];  /* rad/s */
    float load_torque_nm[ARM_USB_JOINT_COUNT];  /* 扣除本体/固定工具重力，保留物体重量，N.m */
    uint8_t load_valid_mask;                    /* bit0~7 对应约定轴顺序 */
} ArmUsbFeedback_t;

#ifdef __cplusplus
extern "C" {
#endif

/** Decode without committing any part of an invalid point. A delta requires its block base. */
bool ArmUsbMessages_DecodePoint(const BoardLinkFrame_t *frame, const uint8_t *base, ArmUsbPoint_t *point);
/** Build the applied command after in-order delivery. */
void ArmUsbMessages_PointControl(const ArmUsbPoint_t *point, ArmUsbControl_t *control);
/** Received and applied are exclusive counts; zero unambiguously means no point yet. */
size_t ArmUsbMessages_EncodeProgress(uint32_t session, uint32_t segment, uint32_t received,
    uint32_t applied, ArmUsbStreamPhase_e phase, uint32_t fault, uint16_t sequence, uint8_t *output, size_t capacity);

/** @brief 校验类型、长度和八轴有限值；失败时保持 command 不变。 */
bool ArmUsbMessages_DecodeCommand(const BoardLinkFrame_t *frame, ArmUsbCommand_t *command);

/** Mode epoch and accepted revision are sampled together with the eight motor-side outputs. */
/** HAL sample stamp, USB session, physical selection, receipt, motor masks, then 7 applied and 8 base motor N·m values.
 * Applied is seven-axis joint-side; base is eight physical drives, before the supplemental torque. */
size_t ArmUsbMessages_EncodeHostLoadState(uint32_t stamp, uint32_t session, uint32_t epoch, uint32_t receipt,
    uint8_t valid, uint8_t limited, const float applied[7], const float base[8],
    uint16_t sequence, uint8_t *out, size_t capacity);

size_t ArmUsbMessages_EncodeWiredState(uint32_t stamp, uint32_t session, uint32_t epoch,
    uint8_t phase, uint8_t valid, const float position[7], const float velocity[7], float opening,
    const float torque[8], uint32_t motor_clock_ms, const uint32_t received_ms[8], const uint8_t tx_source_age[8],
    const uint8_t tx_completion_ms[8], uint16_t sequence, uint8_t *out, size_t capacity);
/** Optional joint-intervention evidence paired with a slow diagnostic snapshot. */
size_t ArmUsbMessages_EncodeMotionTrip(uint32_t stamp, uint32_t session, uint32_t epoch,
    uint32_t event_stamp, uint8_t axis, uint8_t kind, float measured, float boundary,
    uint16_t sequence, uint8_t *out, size_t capacity);
size_t ArmUsbMessages_EncodeCartesian(uint32_t stamp, uint32_t session, uint32_t epoch,
    uint32_t accepted, uint32_t revision, const uint8_t flags[4], const float sent[8],
    const float caps[8], uint16_t seq, uint8_t *out, size_t capacity);

/** @brief 新控制帧的字段/动作校验，失败不更改 control；不判断遥控或设备执行。 */
bool ArmUsbMessages_DecodeControl(const BoardLinkFrame_t *frame, ArmUsbControl_t *control);
/** @brief v2 运行反馈与关节观测；失败或有效观测非有限值时保持 output 不变。 */
size_t ArmUsbMessages_EncodeDiagnostics(const ArmUsbDiagnostics_t *feedback, uint16_t sequence,
                                        uint8_t *output, size_t capacity);

/** @brief 同诊断时间戳的八轴关节侧命令力矩，顺序为重补、闭环、合计。 */
size_t ArmUsbMessages_EncodeTorque(uint32_t stamp, uint32_t session, uint8_t mode, uint8_t valid,
                                  const float gravity[8], const float closed[8], const float total[8],
                                  uint16_t sequence, uint8_t *output, size_t capacity);
/** @brief 解码31B网页遥控载荷；只校验业务封装，DBUS校验与来源选择由RcSystem负责。 */
/** @brief Optional same-snapshot friction and inertial feedforward requests in joint N.m. */
size_t ArmUsbMessages_EncodeDynamics(uint32_t stamp, uint32_t session, uint8_t valid,
                                     const float friction[8], const float inertia[8], uint16_t sequence,
                                     uint8_t *output, size_t capacity);
/** @brief Encode one fault event using the same session and request IDs as control. */
size_t ArmUsbMessages_EncodeFault(uint32_t session, uint32_t request_id, uint32_t event_id,
                                  FaultCode_t code, uint16_t sequence, uint8_t *output, size_t capacity);
bool ArmUsbMessages_DecodeRemote(const BoardLinkFrame_t *frame, ArmUsbRemote_t *remote);
/**
 * @brief 编码 107 字节反馈帧；序号回显最近一次接受的命令序号，启动前为 0。
 * @return 成功返回帧长；空指针、容量不足或有效力矩非有限值时返回 0，不写 output。
 * @note 无效轴的 load_torque_nm 可为 NaN，接收端必须检查有效位。
 */
size_t ArmUsbMessages_EncodeFeedback(const ArmUsbFeedback_t *feedback,
                                      uint16_t command_sequence,
                                      uint8_t *output, size_t capacity);

#ifdef __cplusplus
}
#endif
#endif /* ARM_USB_MESSAGES_H */
