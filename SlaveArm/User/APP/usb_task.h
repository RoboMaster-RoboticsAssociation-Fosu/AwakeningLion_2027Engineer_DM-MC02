/**
 * @file usb_task.h
 * @brief USB通信总实例：队列、业务数据、组帧、会话、交接和统计直接分类。
 * @note 类型和实例供Keil观察；生产写入者仅为本模块及其USB回调。
 *       对外读取一致快照仍通过接口，不能绕过owner直接改公开字段。
 */
#ifndef USB_TASK_H
#define USB_TASK_H

#include "arm_usb_messages.h"
#include "arm_task.h"

#define ARM_USB_RX_RING_BYTES 1024U
#define ARM_USB_TX_GROUP_COUNT 64U
#define ARM_USB_TX_GROUP_BYTES (ARM_USB_DIAGNOSTICS_FRAME_BYTES + ARM_USB_FAULT_FRAME_BYTES + ARM_USB_TORQUE_FRAME_BYTES + ARM_USB_DYNAMICS_FRAME_BYTES + ARM_USB_CARTESIAN_STATE_BYTES + ARM_USB_MOTION_TRIP_BYTES + 2U * (BOARD_LINK_HEADER_BYTES + 2U))
#define ARM_USB_SAMPLE_PERIOD_MS 10U

/** @brief ISR写入原始字节，UsbTask消费；复位标志只由owner统一清理。 */
typedef struct
{
    uint8_t bytes[ARM_USB_RX_RING_BYTES];
    volatile uint16_t read;
    volatile uint16_t write;
    volatile bool reset_pending;
    volatile bool link_reset_pending; /* 物理USB复位会中止在途传输；RX溢出只清流。 */
} ArmUsbRxQueue_t;

/** @brief 一组不可分割的历史反馈；正式会话为一帧最小反馈。 */
typedef struct
{
    uint16_t length;
    uint8_t bytes[ARM_USB_TX_GROUP_BYTES];
} ArmUsbTxGroup_t;

/** @brief 单任务拥有FIFO；在途副本在完成回调前不可重用，ISR只置完成标志。 */
typedef struct
{
    ArmUsbTxGroup_t groups[ARM_USB_TX_GROUP_COUNT];
    uint16_t read;
    uint16_t write;
    uint16_t count;
    uint8_t in_flight[ARM_USB_TX_GROUP_BYTES + 31U + ARM_USB_WIRED_STATE_BYTES + ARM_USB_HOST_LOAD_STATE_BYTES + 2U * (BOARD_LINK_HEADER_BYTES + 2U)]; /* Latest progress before any queued history. */
    uint16_t in_flight_length;
    volatile bool busy;
    volatile bool complete_pending;
} ArmUsbTxQueue_t;

/** @brief 已通过校验的业务内容，不放队列索引或动作消费标志。 */
typedef struct
{
    ArmUsbCommand_t legacy;
    ArmUsbControl_t control;
    uint32_t host_load_id, host_load_epoch, host_load_stamp, host_load_revision;
    float host_load_nm[7], host_opening;
    ArmUsbRemote_t remote;
} ArmUsbRxData_t;

/** @brief 同一次采样的输入快照与业务消息；大对象不占用UsbTask的2KiB栈。 */
typedef struct
{
    ArmTaskSnapshot_t arm;
    ArmUsbFeedback_t legacy;
    ArmUsbDiagnostics_t diagnostics;
    uint32_t last_sample_ms;
    bool sample_started;
} ArmUsbTxData_t;

/** @brief 通用字节流解析工作区，不认识机械臂字段。 */
typedef struct
{
    BoardLinkParser_t parser;
    BoardLinkFrame_t frame;
} ArmUsbFraming_t;

/** @brief 接收序号和时间证据；遥控帧不续租机械臂目标。 */
typedef struct
{
    uint32_t id;
    uint16_t rx_sequence;
    uint16_t legacy_sequence;
    uint32_t control_time_ms;
} ArmUsbSession_t;

/** @brief UsbTask到InputTask的单次交接；标零独立于运动目标。 */
typedef struct
{
    uint32_t consumed_request_id;
    uint32_t zero_request_id;
    uint8_t zero_pending_mask;
    bool control_pending;
} ArmUsbHandoff_t;

/** @brief 提交、完成和丢弃分开计数；溢出不伪装成完整历史。 */
typedef struct
{
    volatile uint32_t rx_command_count;
    volatile uint32_t rx_control_count;
    volatile uint32_t rx_remote_count;
    volatile uint32_t rx_rejected_count;
    volatile uint32_t rx_overflow_count;
    uint32_t tx_submitted_count;
    uint32_t tx_completed_count;
    uint32_t tx_busy_count;
    uint32_t tx_overflow_count;
    uint32_t tx_reset_dropped_count;
    uint32_t tx_encode_error_count;
    uint16_t tx_high_watermark;
} ArmUsbStats_t;

/* Ring slots are owned by UsbTask. A point is retired only on ArmTask feedback. */
#define ARM_USB_STREAM_WINDOW 8U
typedef struct
{
    bool present;
    uint8_t type, length;
    uint8_t wire[ARM_USB_STREAM_PREFIX + ARM_USB_STREAM_VALUES];
    ArmUsbPoint_t point;
} ArmUsbStreamSlot_t;

typedef struct
{
    uint32_t segment, fence, received, applied, dispatched, dispatch_tick, dispatch_stamp, fault;
    ArmUsbStreamPhase_e phase;
    bool dirty, revoke;
    uint8_t base[ARM_USB_STREAM_VALUES];
    ArmUsbStreamSlot_t slots[ARM_USB_STREAM_WINDOW];
    BoardLinkFrame_t decode_frame;
} ArmUsbStream_t;

/** @brief 固定USB owner的唯一总实例；所有分类直接包含，不保留影子g_arm_usb_io。 */
typedef struct
{
    ArmUsbRxQueue_t rx_queue;
    ArmUsbTxQueue_t tx_queue;
    ArmUsbRxData_t rx_data;
    ArmUsbTxData_t tx_data;
    ArmUsbFraming_t framing;
    ArmUsbSession_t session;
    ArmUsbHandoff_t handoff;
    ArmUsbStream_t stream;
    ArmUsbStats_t stats;
} UsbTaskState_t;

#ifdef __cplusplus
extern "C" {
#endif

extern UsbTaskState_t g_arm_usb;

/** @brief CubeMX 的 StartUsbTask 初始化 USB_DEVICE 后进入此任务循环。 */
void UsbTask_Run(void);
/** @brief CDC初始化/反初始化回调：标记清流、丢弃旧历史并唤醒owner。 */
void UsbTask_OnReset(void);
/** @brief USB回调复制字节并唤醒owner；不在中断中解析业务。 */
void UsbTask_OnRx(const uint8_t *data, uint32_t length);
/** @brief CDC完整传输（含必要ZLP）完成后通知owner继续发送。 */
void UsbTask_OnTxComplete(void);
/** @brief 单次提取控制更新；保留许可，独立消费标零，不重复执行旧请求。 */
void UsbTask_TakeArmCommand(ArmTaskCommand_t *command, uint32_t now_ms);
#ifdef __cplusplus
}
#endif
#endif /* USB_TASK_H */
