/**
 * @file usb_task.c
 * @brief 接收字节队列 → 通用拆帧 → 业务解码/交接；周期采样 → FIFO → 异步发送。
 * @note UsbTask独占协议和FIFO；USB回调只入队/标记/通知。ArmTask仍独占电机输出。
 */
#include "usb_task.h"
#include "arm_fault_system.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_usb.h"
#include "rc_system.h"
#include "cmsis_os2.h"
#include "stm32h7xx_hal.h"
#include <math.h>
#include <string.h>

typedef char ArmUsbJointCountCheck[(ARM_USB_JOINT_COUNT == ARM_JOINT_COUNT) ? 1 : -1];
typedef char ArmUsbGroupCapacityCheck[(ARM_USB_DIAGNOSTICS_FRAME_BYTES <= ARM_USB_TX_GROUP_BYTES &&
    ARM_USB_FEEDBACK_FRAME_BYTES <= ARM_USB_TX_GROUP_BYTES) ? 1 : -1];

UsbTaskState_t g_arm_usb;

/* CMSIS-RTOS2 句柄由 freertos.c 的 MX_FREERTOS_Init 在调度器启动前赋值。 */
extern osThreadId_t usbTaskHandle;

static void usb_task_wake_from_isr(void)
{
    BaseType_t higher_priority_woken = pdFALSE;
    if (usbTaskHandle != NULL)
    {
        vTaskNotifyGiveFromISR((TaskHandle_t)usbTaskHandle, &higher_priority_woken);
        portYIELD_FROM_ISR(higher_priority_woken);
    }
}

/** @brief 丢弃尚未发送的旧历史；只有物理USB复位才可复用已中止的在途缓冲。 */
static void arm_usb_discard_history(bool transfer_aborted)
{
    ArmUsbTxQueue_t *queue = &g_arm_usb.tx_queue;
    g_arm_usb.stats.tx_reset_dropped_count += queue->count;
    queue->read = 0U;
    queue->write = 0U;
    queue->count = 0U;
    if (transfer_aborted)
    {
        if (queue->busy) { g_arm_usb.stats.tx_reset_dropped_count++; }
        queue->busy = false;
        queue->complete_pending = false;
        queue->in_flight_length = 0U;
    }
    g_arm_usb.tx_data.sample_started = false;
}

void UsbTask_TakeArmCommand(ArmTaskCommand_t *command, uint32_t now_ms)
{
    bool enabled;
    bool freeze;
    uint32_t joint;
    ArmUsbControl_t control;
    if (command == NULL) { return; }
    enabled = command->enabled;
    freeze = command->freeze_targets;
    *command = (ArmTaskCommand_t){.enabled=enabled,.freeze_targets=freeze,.application_control=true};
    taskENTER_CRITICAL();
    control = g_arm_usb.rx_data.control;
    command->zero_request_mask = g_arm_usb.rx_queue.reset_pending ? 0U : g_arm_usb.handoff.zero_pending_mask;
    g_arm_usb.handoff.zero_pending_mask = 0U;
    command->application_session = g_arm_usb.session.id;
    command->application_lease_valid = g_arm_usb.session.id != 0U && !g_arm_usb.rx_queue.reset_pending &&
        (uint32_t)(now_ms - g_arm_usb.session.control_time_ms) <= ARM_USB_STREAM_LEASE_MS && !g_arm_usb.stream.revoke;
    command->gripper_lease_valid = command->application_lease_valid;
    if (!g_arm_usb.rx_queue.reset_pending &&
        now_ms - g_arm_usb.rx_data.host_load_stamp <= ARM_USB_HOST_LOAD_TTL_MS)
    {
        command->host_load_id = g_arm_usb.rx_data.host_load_id;
        command->host_load_epoch = g_arm_usb.rx_data.host_load_epoch;
        command->host_load_stamp = g_arm_usb.rx_data.host_load_stamp;
        command->host_load_revision = g_arm_usb.rx_data.host_load_revision;
        command->host_opening = g_arm_usb.rx_data.host_opening;
        memcpy(command->host_load_nm, g_arm_usb.rx_data.host_load_nm, sizeof(command->host_load_nm));
    }
    if (!g_arm_usb.handoff.control_pending || control.request_id == g_arm_usb.handoff.consumed_request_id)
    {
        g_arm_usb.handoff.control_pending = false;
        taskEXIT_CRITICAL();
        return;
    }
    g_arm_usb.handoff.control_pending = false;
    g_arm_usb.handoff.consumed_request_id = control.request_id;
    taskEXIT_CRITICAL();
    command->application_request_update = true;
    command->application_request_id = control.request_id;
    command->application_stop = control.action != ARM_USB_CONTROL_TARGET &&
        control.action != ARM_USB_CONTROL_DRIVE_TARGET && control.action != ARM_USB_CONTROL_MOTOR_TARGET &&
        control.action != ARM_USB_CONTROL_TIMED_REFERENCE;
    command->application_timed_reference = control.action == ARM_USB_CONTROL_TIMED_REFERENCE;
    if (command->application_timed_reference)
    {
        command->application_trajectory_time_ms = control.trajectory_time_ms;
        memcpy(command->application_velocity_rad_s, control.joint_velocity_rad_s,
               sizeof(control.joint_velocity_rad_s));
    }
    command->application_motor_debug = control.action == ARM_USB_CONTROL_MOTOR_TARGET;
    if (control.action == ARM_USB_CONTROL_TORQUE_MODE)
    {
        command->torque_mode_update = true;
        command->torque_mode = (ArmTorqueMode_e)control.value;
        return;
    }
    command->gripper_request.id = control.request_id;
    command->gripper_request.value = control.value;
    if (control.action == ARM_USB_CONTROL_HOME && control.home_parameters_present)
    {
        command->gripper_request.home_parameters_present = true;
        memcpy(command->gripper_request.home_parameters, control.home_parameters,
               sizeof(control.home_parameters));
        command->gripper_request.home_contact_duration_ms = control.home_contact_duration_ms;
        command->gripper_request.home_timeout_ms = control.home_timeout_ms;
    }
    /* 插值参数与驱动范围由ArmTask owner从本地配置填充，USB只承载动作/目标。 */
    if (control.action == ARM_USB_CONTROL_MOTOR_TARGET)
    {
        /* 左侧电机测试只更新一台的驱动角，不创建夹爪动作或解释开度。 */
        command->target_update_mask = control.target_mask;
        for (joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        {
            if ((control.target_mask & (uint8_t)(1U << joint)) != 0U)
            { command->joint_target_rad[joint] = control.value; }
        }
    }
    else if (control.action == ARM_USB_CONTROL_TARGET || control.action == ARM_USB_CONTROL_DRIVE_TARGET ||
        command->application_timed_reference)
    {
        command->target_update_mask = control.target_mask;
        for (joint = 0U; joint < 7U; ++joint) { command->joint_target_rad[joint] = control.joint_rad[joint]; }
        if ((control.target_mask & 0xC0U) != 0U)
        {
            command->gripper_request_update = true;
            command->gripper_request.action = control.action == ARM_USB_CONTROL_DRIVE_TARGET ? ARM_GRIPPER_DRIVE_TARGET
                : ((control.target_mask & 0x80U) != 0U ? ARM_GRIPPER_OPENING : ARM_GRIPPER_ROLL);
            command->gripper_request.timed_roll = command->application_timed_reference;
            command->gripper_request.roll_velocity_rad_s = control.joint_velocity_rad_s[6];
            command->gripper_request.roll_update = (control.target_mask & 0x40U) != 0U;
            command->gripper_request.roll_target_rad = control.joint_rad[6];
        }
    }
    else
    {
        static const ArmGripperAction_e actions[] = {
            ARM_GRIPPER_NONE, ARM_GRIPPER_STOP, ARM_GRIPPER_JOG,
            ARM_GRIPPER_CAPTURE_CLOSED, ARM_GRIPPER_CAPTURE_OPEN, ARM_GRIPPER_HOME
        };
        command->gripper_request_update = true;
        command->gripper_request.action = actions[control.action];
    }
}

void UsbTask_OnReset(void)
{
    const UBaseType_t mask = taskENTER_CRITICAL_FROM_ISR();
    g_arm_usb.rx_queue.read = 0U;
    g_arm_usb.rx_queue.write = 0U;
    g_arm_usb.rx_queue.reset_pending = true;
    g_arm_usb.rx_queue.link_reset_pending = true;
    taskEXIT_CRITICAL_FROM_ISR(mask);
    usb_task_wake_from_isr();
}

void UsbTask_OnRx(const uint8_t *data, uint32_t length)
{
    uint32_t free_bytes;
    UBaseType_t mask;
    if (data == NULL || length == 0U) { return; }
    mask = taskENTER_CRITICAL_FROM_ISR();
    free_bytes = (uint32_t)((g_arm_usb.rx_queue.read + ARM_USB_RX_RING_BYTES -
        g_arm_usb.rx_queue.write - 1U) % ARM_USB_RX_RING_BYTES);
    if (length > free_bytes)
    {
        /* 丢弃整块并清理半帧，不能把丢字节前后的内容拼成一次控制请求。 */
        g_arm_usb.rx_queue.read = 0U;
        g_arm_usb.rx_queue.write = 0U;
        g_arm_usb.rx_queue.reset_pending = true;
        g_arm_usb.stats.rx_overflow_count++;
    }
    else
    {
        uint32_t write = g_arm_usb.rx_queue.write;
        uint32_t first = ARM_USB_RX_RING_BYTES - write;
        if (first > length) { first = length; }
        memcpy(&g_arm_usb.rx_queue.bytes[write], data, first);
        if (length > first) { memcpy(g_arm_usb.rx_queue.bytes, data + first, length - first); }
        g_arm_usb.rx_queue.write = (uint16_t)((write + length) % ARM_USB_RX_RING_BYTES);
    }
    taskEXIT_CRITICAL_FROM_ISR(mask);
    usb_task_wake_from_isr();
}

void UsbTask_OnTxComplete(void)
{
    const UBaseType_t mask = taskENTER_CRITICAL_FROM_ISR();
    if (g_arm_usb.tx_queue.busy) { g_arm_usb.tx_queue.complete_pending = true; }
    taskEXIT_CRITICAL_FROM_ISR(mask);
    usb_task_wake_from_isr();
}

/** UsbTask retires this segment permanently; STOP and a new session fence late frames. */
static void arm_usb_close_stream(bool revoke)
{
    ArmUsbStream_t *s = &g_arm_usb.stream;
    if (s->segment && s->phase != ARM_USB_STREAM_CLOSED)
    {
        taskENTER_CRITICAL();
        s->phase = ARM_USB_STREAM_CLOSED;
        s->dirty = true;
        s->revoke = revoke;
        if (revoke) { g_arm_usb.handoff.control_pending = false; }
        taskEXIT_CRITICAL();
    }
}

/** Stage out-of-order wire bytes; decode only the contiguous prefix against its real key. */
static void arm_usb_receive_point(const BoardLinkFrame_t *frame)
{
    ArmUsbStream_t *s = &g_arm_usb.stream;
    if (frame->length < ARM_USB_STREAM_PREFIX ||
        frame->length > ARM_USB_STREAM_PREFIX + ARM_USB_STREAM_VALUES) { return; }
    uint32_t header[3];
    /* STM32H7 is little endian. memcpy permits unaligned wire offsets. */
    memcpy(header, frame->payload, sizeof(header));
    uint32_t segment = header[1], index = header[2];
    uint16_t advance = (uint16_t)(frame->sequence - g_arm_usb.session.rx_sequence);
    uint32_t now = HAL_GetTick();
    if (!header[0] || header[0] != g_arm_usb.session.id || !segment ||
        index >= UINT32_MAX - segment || !advance || advance >= 0x8000U ||
        g_arm_usb.rx_queue.reset_pending) { return; }
    g_arm_usb.session.rx_sequence = frame->sequence;
    if (s->segment == segment && s->phase == ARM_USB_STREAM_CLOSED) { s->dirty = true; return; }
    if ((uint32_t)(now - g_arm_usb.session.control_time_ms) > ARM_USB_STREAM_LEASE_MS)
    {
        arm_usb_close_stream(true);
        return;
    }
    if (segment != s->segment)
    {
        uint32_t distance = segment - s->fence;
        if ((s->segment && s->phase != ARM_USB_STREAM_CLOSED) || s->revoke ||
            !distance || distance >= 0x80000000U || index >= ARM_USB_STREAM_WINDOW) { return; }
        memset(s->slots, 0, sizeof(s->slots));
        s->segment = segment;
        s->fence = segment;
        s->received = s->applied = s->dispatched = s->fault = 0U;
        s->phase = ARM_USB_STREAM_WAITING;
    }
    s->dirty = true;
    if (index < s->received || index - s->applied >= ARM_USB_STREAM_WINDOW) { return; }
    ArmUsbStreamSlot_t *slot = &s->slots[index % ARM_USB_STREAM_WINDOW];
    if (!slot->present)
    {
        slot->present = true;
        slot->type = frame->type;
        slot->length = (uint8_t)frame->length;
        memcpy(slot->wire, frame->payload, frame->length);
    }
    while (s->received - s->applied < ARM_USB_STREAM_WINDOW)
    {
        slot = &s->slots[s->received % ARM_USB_STREAM_WINDOW];
        if (!slot->present) { break; }
        s->decode_frame.type = slot->type;
        s->decode_frame.length = slot->length;
        memcpy(s->decode_frame.payload, slot->wire, slot->length);
        if (!ArmUsbMessages_DecodePoint(&s->decode_frame, s->base, &slot->point))
        {
            slot->present = false;
            g_arm_usb.stats.rx_rejected_count++;
            break;
        }
        if (slot->point.index % ARM_USB_STREAM_BLOCK == 0U)
        { memcpy(s->base, slot->point.values, sizeof(s->base)); }
        s->received++;
        g_arm_usb.session.control_time_ms = now;
        g_arm_usb.stats.rx_control_count++;
    }
}

/** Deliver points once, paced by the trajectory and confirmed by the motor owner.
 * A delayed delivery shifts the following due time; queued points never burst to catch up. */
static void arm_usb_run_stream(uint32_t now)
{
    ArmUsbStream_t *s = &g_arm_usb.stream;
    if (!s->segment || s->phase == ARM_USB_STREAM_CLOSED) { return; }
    if ((uint32_t)(now - g_arm_usb.session.control_time_ms) > ARM_USB_STREAM_LEASE_MS)
    { arm_usb_close_stream(true); return; }
    ArmTaskSnapshot_t *arm = &g_arm_usb.tx_data.arm;
    ArmTask_ReadSnapshot(arm);
    if (arm->application_session == g_arm_usb.session.id && s->dispatched &&
        arm->application_request_id == s->segment + s->dispatched - 1U)
    {
        if (!arm->application_accepted || !arm->application_timed_reference || !arm->enabled)
        {
            if (arm->application_fault_request_id >= s->segment &&
                arm->application_fault_request_id <= arm->application_request_id)
            { s->fault = arm->application_fault; }
            arm_usb_close_stream(true);
            return;
        }
        if (s->applied < s->dispatched)
        {
            s->slots[s->applied % ARM_USB_STREAM_WINDOW].present = false;
            s->applied = s->dispatched;
            s->phase = ARM_USB_STREAM_RUNNING;
            s->dirty = true;
        }
    }
    if (s->applied != s->dispatched || s->dispatched == s->received) { return; }
    ArmUsbPoint_t *next = &s->slots[s->dispatched % ARM_USB_STREAM_WINDOW].point;
    if (s->dispatched && next->time_ms <= s->dispatch_stamp) { arm_usb_close_stream(true); return; }
    uint32_t interval = next->time_ms - s->dispatch_stamp;
    uint32_t elapsed = now - s->dispatch_tick;
    if (s->dispatched && elapsed < interval) { return; }
    taskENTER_CRITICAL();
    if (!g_arm_usb.handoff.control_pending && !g_arm_usb.rx_queue.reset_pending)
    {
        ArmUsbMessages_PointControl(next, &g_arm_usb.rx_data.control);
        g_arm_usb.handoff.control_pending = true;
        /* Carry ordinary task jitter; after a missed interval restart pacing at this dispatch. */
        s->dispatch_tick = s->dispatched && elapsed - interval < interval ?
            s->dispatch_tick + interval : now;
        s->dispatch_stamp = next->time_ms;
        s->dispatched++;
    }
    taskEXIT_CRITICAL();
}

/** @brief Dispatch a complete RX frame, committing only if its USB session is still current. */
static void arm_usb_dispatch_frame(const BoardLinkFrame_t *frame)
{
    if (frame->type == ARM_USB_MESSAGE_POINT || frame->type == ARM_USB_MESSAGE_DELTA)
    {
        arm_usb_receive_point(frame);
        return;
    }
    if (frame->type == ARM_USB_MESSAGE_REMOTE)
    {
        ArmUsbRemote_t remote;
        bool accepted = false;
        if (!ArmUsbMessages_DecodeRemote(frame, &remote))
        {
            g_arm_usb.stats.rx_rejected_count++;
            ArmFaultSystem_Report(0U, 0U, FaultCode_Make(FAULT_MODULE_USB, FAULT_PHASE_RECEIVE, FAULT_OBJECT_ALL, FAULT_CHECK_FRAME, FAULT_CONDITION_INVALID));
            return;
        }
        taskENTER_CRITICAL();
        {
            uint16_t advance = (uint16_t)(frame->sequence - g_arm_usb.session.rx_sequence);
            if (!g_arm_usb.rx_queue.reset_pending && g_arm_usb.session.id != 0U &&
                remote.session == g_arm_usb.session.id && advance != 0U && advance < 0x8000U)
            {
                accepted = RcSystem_OnWebRemote(remote.dbus, remote.controller, remote.sequence, remote.active);
                if (accepted)
                {
                    g_arm_usb.rx_data.remote = remote;
                    g_arm_usb.session.rx_sequence = frame->sequence;
                    g_arm_usb.stats.rx_remote_count++;
                }
            }
        }
        taskEXIT_CRITICAL();
        if (!accepted) { g_arm_usb.stats.rx_rejected_count++; }
        return;
    }
    if (frame->type == ARM_USB_MESSAGE_CONTROL)
    {
        ArmUsbControl_t control;
        if (!ArmUsbMessages_DecodeControl(frame, &control))
        {
            g_arm_usb.stats.rx_rejected_count++;
            ArmFaultSystem_Report(0U, 0U, FaultCode_Make(FAULT_MODULE_USB, FAULT_PHASE_RECEIVE, FAULT_OBJECT_ALL, FAULT_CHECK_FRAME, FAULT_CONDITION_INVALID));
            return;
        }
        taskENTER_CRITICAL();
        {
            uint16_t advance = (uint16_t)(frame->sequence - g_arm_usb.session.rx_sequence);
            bool new_session = control.session != g_arm_usb.session.id;
            if (!g_arm_usb.rx_queue.reset_pending &&
                ((new_session && control.action == ARM_USB_CONTROL_STOP) ||
                 (!new_session && advance != 0U && advance < 0x8000U)))
            {
                if (control.action == ARM_USB_CONTROL_HOST_LOAD)
                {
                    /* Latest-value mailbox independent of ordered trajectory and STOP. */
                    ArmUsbRxData_t *rx = &g_arm_usb.rx_data;
                    uint32_t advance_ms = control.cart_stamp - rx->host_load_stamp;
                    bool newer = !rx->host_load_id || rx->host_load_epoch != control.cart_epoch ||
                        (advance_ms != 0U && advance_ms < 0x80000000U);
                    if (!new_session && control.cart_epoch == g_arm_usb.tx_data.arm.tcp_epoch &&
                        newer && (uint32_t)(HAL_GetTick()-control.cart_stamp) <= ARM_USB_HOST_LOAD_TTL_MS)
                    {
                        rx->host_load_id = control.request_id;
                        rx->host_load_epoch = control.cart_epoch;
                        rx->host_load_stamp = control.cart_stamp;
                        rx->host_load_revision = control.cart_revision;
                        rx->host_opening = control.value;
                        memcpy(rx->host_load_nm, control.cart, sizeof(rx->host_load_nm));
                        g_arm_usb.session.rx_sequence = frame->sequence;
                        g_arm_usb.stats.rx_control_count++;
                    }
                    else { g_arm_usb.stats.rx_rejected_count++; }
                    taskEXIT_CRITICAL();
                    return;
                }
                if (control.action == ARM_USB_CONTROL_CARTESIAN || control.action == ARM_USB_CONTROL_EFFORT)
                {
                    g_arm_usb.stats.rx_rejected_count++;
                    taskEXIT_CRITICAL();
                    return;
                }
                if (control.action == ARM_USB_CONTROL_STOP &&
                    (new_session || control.request_id != g_arm_usb.rx_data.control.request_id))
                {
                    g_arm_usb.rx_data.host_load_id = 0U;
                }
                if (new_session)
                {
                    memset(&g_arm_usb.stream, 0, sizeof(g_arm_usb.stream));
                    arm_usb_discard_history(false);
                    g_arm_usb.handoff = (ArmUsbHandoff_t){0};
                    RcSystem_ClearWebRemote();
                }
                g_arm_usb.session.id = control.session;
                g_arm_usb.session.rx_sequence = frame->sequence;
                g_arm_usb.stats.rx_control_count++;
                if (control.action == ARM_USB_CONTROL_SET_ZERO)
                {
                    if (control.request_id != g_arm_usb.handoff.zero_request_id)
                    {
                        g_arm_usb.handoff.zero_pending_mask |= control.target_mask;
                        g_arm_usb.handoff.zero_request_id = control.request_id;
                    }
                }
                else
                {
                    arm_usb_close_stream(false);
                    g_arm_usb.stream.revoke = false;
                    if (new_session || (uint32_t)(control.request_id - g_arm_usb.stream.fence) < 0x80000000U)
                    { g_arm_usb.stream.fence = control.request_id; }
                    if ((control.action != ARM_USB_CONTROL_TIMED_REFERENCE && control.action != ARM_USB_CONTROL_EFFORT && control.action != ARM_USB_CONTROL_CARTESIAN) ||
                        g_arm_usb.rx_data.control.request_id != control.request_id)
                    { g_arm_usb.session.control_time_ms = HAL_GetTick(); }
                    g_arm_usb.rx_data.control = control;
                    g_arm_usb.handoff.control_pending = true;
                }
            }
            else { g_arm_usb.stats.rx_rejected_count++; }
        }
        taskEXIT_CRITICAL();
        return;
    }
    {
        ArmUsbCommand_t command;
        if (!ArmUsbMessages_DecodeCommand(frame, &command))
        {
            g_arm_usb.stats.rx_rejected_count++;
            ArmFaultSystem_Report(0U, 0U, FaultCode_Make(FAULT_MODULE_USB, FAULT_PHASE_RECEIVE, FAULT_OBJECT_ALL, FAULT_CHECK_FRAME, FAULT_CONDITION_INVALID));
            return;
        }
        taskENTER_CRITICAL();
        if (!g_arm_usb.rx_queue.reset_pending)
        {
            g_arm_usb.rx_data.legacy = command;
            g_arm_usb.session.legacy_sequence = frame->sequence;
            g_arm_usb.stats.rx_command_count++;
        }
        taskEXIT_CRITICAL();
    }
}

#define ARM_USB_RX_CHUNK_BYTES 64U

/** @brief Drain a bounded batch. Reset the parser before consuming the next USB stream. */
static void arm_usb_process_rx(void)
{
    uint8_t bytes[ARM_USB_RX_CHUNK_BYTES];
    uint32_t received = 0U;
    while (received < ARM_USB_RX_RING_BYTES)
    {
        uint16_t read;
        uint16_t write;
        uint16_t count;
        uint16_t index;
        taskENTER_CRITICAL();
        if (g_arm_usb.rx_queue.reset_pending)
        {
            arm_usb_discard_history(g_arm_usb.rx_queue.link_reset_pending);
            g_arm_usb.rx_queue.reset_pending = false;
            g_arm_usb.rx_queue.link_reset_pending = false;
            g_arm_usb.framing.parser.used = 0U;
            memset(&g_arm_usb.stream, 0, sizeof(g_arm_usb.stream));
            g_arm_usb.session = (ArmUsbSession_t){0};
            g_arm_usb.rx_data.host_load_id = 0U;
            g_arm_usb.handoff = (ArmUsbHandoff_t){0};
            RcSystem_ClearWebRemote();
        }
        read = g_arm_usb.rx_queue.read;
        write = g_arm_usb.rx_queue.write;
        count = (uint16_t)((write >= read ? write : ARM_USB_RX_RING_BYTES) - read);
        if (count > sizeof(bytes)) { count = sizeof(bytes); }
        if (count > ARM_USB_RX_RING_BYTES - received) { count = (uint16_t)(ARM_USB_RX_RING_BYTES - received); }
        if (count != 0U)
        {
            memcpy(bytes, &g_arm_usb.rx_queue.bytes[read], count);
            g_arm_usb.rx_queue.read = (uint16_t)((read + count) % ARM_USB_RX_RING_BYTES);
        }
        taskEXIT_CRITICAL();
        if (count == 0U) { break; }
        received += count;
        for (index = 0U; index < count; ++index)
        {
            if (g_arm_usb.rx_queue.reset_pending) { break; }
            if (BoardLinkProtocol_PushByte(&g_arm_usb.framing.parser, bytes[index], &g_arm_usb.framing.frame))
            {
                arm_usb_dispatch_frame(&g_arm_usb.framing.frame);
            }
        }
    }
}

/** @brief 到期才生成一组反馈；满时整组拒绝，保留先前的历史与在途数据。 */
static void arm_usb_sample(uint32_t now_ms)
{
    ArmUsbTxQueue_t *queue = &g_arm_usb.tx_queue;
    ArmUsbTxGroup_t *group;
    ArmUsbFeedback_t *feedback = &g_arm_usb.tx_data.legacy;
    ArmUsbDiagnostics_t *diagnostics = &g_arm_usb.tx_data.diagnostics;
    ArmTaskSnapshot_t *arm_snapshot = &g_arm_usb.tx_data.arm;
    uint32_t joint;
    size_t frame_bytes;
    if (g_arm_usb.tx_data.sample_started &&
        (uint32_t)(now_ms - g_arm_usb.tx_data.last_sample_ms) < ARM_USB_SAMPLE_PERIOD_MS) { return; }
    g_arm_usb.tx_data.sample_started = true;
    g_arm_usb.tx_data.last_sample_ms = now_ms;
    if (queue->count == ARM_USB_TX_GROUP_COUNT)
    {
        g_arm_usb.stats.tx_overflow_count++;
        return;
    }
    group = &queue->groups[queue->write];
    /* 只读取 ArmTask 发布的真实反馈，离线轴使用 NaN，避免伪造零角度。 */
    ArmTask_ReadSnapshot(arm_snapshot);
    for (joint = 0U; joint < ARM_USB_JOINT_COUNT; ++joint)
    {
        feedback->angle_rad[joint] = arm_snapshot->joint_feedback[joint].valid
                                       ? arm_snapshot->joint_feedback[joint].angle_rad : NAN;
        feedback->velocity_rad_s[joint] = arm_snapshot->joint_feedback[joint].valid
                                            ? arm_snapshot->joint_feedback[joint].velocity_rad_s : NAN;
    }

    /* BEGIN 通信搭建阶段：重力模型/负载估算尚未接入，不能上传原始电机力矩冒充负载。
     * 范围仅负载字段；真实负载估算发布路径接入后，替换本段并按轴设置有效位。
     */
    feedback->load_valid_mask = 0U;
    for (joint = 0U; joint < ARM_USB_JOINT_COUNT; ++joint)
    {
        feedback->load_torque_nm[joint] = NAN;
    }
    /* END 通信搭建阶段的负载不可用表示。 */

    if (g_arm_usb.session.id != 0U)
    {
        *diagnostics = (ArmUsbDiagnostics_t){0};
        diagnostics->time_ms = arm_snapshot->sample_time_ms;
        diagnostics->session = g_arm_usb.session.id;
        diagnostics->applied_request_id = arm_snapshot->application_request_id;
        diagnostics->phase = (uint8_t)arm_snapshot->gripper.phase;
        diagnostics->flags = (uint8_t)((arm_snapshot->enabled ? 1U : 0U) |
            (arm_snapshot->application_lease_valid ? 2U : 0U) | (arm_snapshot->gripper.homed ? 4U : 0U) |
            (arm_snapshot->gripper.active ? 8U : 0U) | (arm_snapshot->joint_feedback[ARM_JOINT_GRIP].valid ? 16U : 0U) |
            (arm_snapshot->application_accepted ? 32U : 0U) | (arm_snapshot->application_completed ? 64U : 0U) |
            (arm_snapshot->gripper.home_configured ? 128U : 0U));
        for (joint = 0U; joint < ARM_USB_JOINT_COUNT; ++joint)
        {
            const ArmJointFeedback_t *measured = &arm_snapshot->joint_feedback[joint];
            ArmMotorLinkState_e link = arm_snapshot->motor_link_state[joint];
            bool valid = measured->valid;
            diagnostics->position[joint] = valid ? measured->angle_rad : NAN;
            /* 使用 ArmTask 的在线/故障判定，避免将过时 CAN 力矩作为有效样本。 */
            if (valid && (link == ARM_MOTOR_LINK_ONLINE || link == ARM_MOTOR_LINK_DISABLED ||
                          link == ARM_MOTOR_LINK_ENABLED) && isfinite(measured->angle_rad) &&
                isfinite(measured->velocity_rad_s) && isfinite(measured->torque_nm))
            {
                diagnostics->motion_feedback_mask |= (uint8_t)(1U << joint);
                diagnostics->velocity_rad_s[joint] = measured->velocity_rad_s;
                diagnostics->feedback_torque_nm[joint] = measured->torque_nm;
            }
            diagnostics->applied_target[joint] = arm_snapshot->applied_target_rad[joint];
            diagnostics->motor_link[joint] = (uint8_t)arm_snapshot->motor_link_state[joint];
            if (arm_snapshot->motor_error[joint] != FAULT_NONE)
            { diagnostics->motor_fault_mask |= (uint8_t)(1U << joint); }
            if (valid) { diagnostics->valid_mask |= (uint8_t)(1U << joint); }
        }
        diagnostics->grip_drive_rad = diagnostics->position[ARM_JOINT_GRIP];
        diagnostics->position[ARM_JOINT_GRIP] = arm_snapshot->gripper.opening;
        diagnostics->closed_coordinate_rad = arm_snapshot->gripper.homed ? arm_snapshot->gripper.closed_coordinate_rad : NAN;
        diagnostics->grip_drive_target_rad = arm_snapshot->applied_target_rad[ARM_JOINT_GRIP];
        if (arm_snapshot->gripper.homed && isfinite(arm_snapshot->gripper.opening) &&
            arm_snapshot->gripper.configured_travel_rad != 0.0f)
        {
            float travel = arm_snapshot->gripper.configured_travel_rad;
            /* ArmTask 已在下发时锁存同一时刻的开合坐标。 */
            diagnostics->applied_target[ARM_JOINT_GRIP] = (arm_snapshot->applied_grip_coordinate_rad -
                arm_snapshot->gripper.closed_coordinate_rad) / travel;
        }
        else
        {
            diagnostics->applied_target[ARM_JOINT_GRIP] = NAN;
            diagnostics->valid_mask &= 0x7FU;
        }
        /* 临时归零诊断；接触判断故障定位后移除。 */
        diagnostics->home_closing_torque_nm = arm_snapshot->gripper.home_closing_torque_nm;
        diagnostics->home_relative_speed_rad_s = arm_snapshot->gripper.home_relative_speed_rad_s;
        diagnostics->home_contact_elapsed_ms = arm_snapshot->gripper.home_contact_elapsed_ms;
        diagnostics->home_contact_flags = arm_snapshot->gripper.home_contact_flags;
        {
            RcSystemSourceStatus_t source;
            RcSystem_ReadSourceStatus(&source);
            diagnostics->remote_generation = source.generation;
            diagnostics->remote_source = (uint8_t)source.source;
            diagnostics->physical_live = source.physical_live;
            diagnostics->web_live = source.web_live;
            diagnostics->rearm_required = source.rearm_required;
        }
        ArmFaultEvent_t fault;
        size_t event_bytes = 0U;
        /* Pair the event with the next diagnostic frame, ahead of its state updates. */
        if (ArmFaultSystem_Take(&fault) && (fault.session == 0U || fault.session == g_arm_usb.session.id))
        {
            event_bytes = ArmUsbMessages_EncodeFault(g_arm_usb.session.id, fault.request_id,
                fault.event_id, fault.code, g_arm_usb.session.rx_sequence, group->bytes, sizeof(group->bytes));
        }
        size_t torque_bytes = ArmUsbMessages_EncodeTorque(diagnostics->time_ms, diagnostics->session,
            (uint8_t)arm_snapshot->torque_mode, arm_snapshot->torque_valid_mask,
            arm_snapshot->gravity_torque_nm, arm_snapshot->closed_loop_torque_nm,
            arm_snapshot->output_torque_nm, g_arm_usb.session.rx_sequence, group->bytes + event_bytes,
            sizeof(group->bytes) - event_bytes);
        event_bytes += torque_bytes;
        event_bytes += ArmUsbMessages_EncodeDynamics(diagnostics->time_ms, diagnostics->session,
            arm_snapshot->torque_valid_mask, arm_snapshot->friction_torque_nm, arm_snapshot->inertia_torque_nm,
            g_arm_usb.session.rx_sequence, group->bytes + event_bytes, sizeof(group->bytes) - event_bytes);
        if (arm_snapshot->tcp_epoch) {
            const ArmMotionTrip_t *trip=&arm_snapshot->tcp_trip;
            /* Keep older status packets byte-compatible. Repeat terminal evidence
             * in HOLD so a lost diagnostic does not erase the trigger. */
            if (trip->kind && ((arm_snapshot->tcp_flags[0]==3U && (arm_snapshot->tcp_flags[2]>>1)==6U) ||
                (arm_snapshot->tcp_flags[0]==2U && diagnostics->time_ms-trip->stamp_ms<=ARM_USB_EFFORT_TTL_MS))) {
                event_bytes+=ArmUsbMessages_EncodeMotionTrip(diagnostics->time_ms,diagnostics->session,
                    arm_snapshot->tcp_epoch,trip->stamp_ms,trip->axis,trip->kind,trip->measured,trip->boundary,
                    g_arm_usb.session.rx_sequence,group->bytes+event_bytes,sizeof(group->bytes)-event_bytes);
            }
            event_bytes += ArmUsbMessages_EncodeCartesian(diagnostics->time_ms, diagnostics->session,
                arm_snapshot->tcp_epoch, arm_snapshot->tcp_id, arm_snapshot->tcp_revision,
                arm_snapshot->tcp_flags, arm_snapshot->tcp_sent, arm_snapshot->tcp_cap,
                g_arm_usb.session.rx_sequence, group->bytes + event_bytes, sizeof(group->bytes)-event_bytes);
        }
        frame_bytes = ArmUsbMessages_EncodeDiagnostics(diagnostics, g_arm_usb.session.rx_sequence,
            group->bytes + event_bytes, sizeof(group->bytes) - event_bytes);
        if (frame_bytes != 0U) { frame_bytes += event_bytes; }
    }
    else
    {
        frame_bytes = ArmUsbMessages_EncodeFeedback(feedback, g_arm_usb.session.legacy_sequence,
            group->bytes, sizeof(group->bytes));
    }
    if (frame_bytes == 0U)
    {
        g_arm_usb.stats.tx_encode_error_count++;
        return;
    }
    group->length = (uint16_t)frame_bytes;
    queue->write = (uint16_t)((queue->write + 1U) % ARM_USB_TX_GROUP_COUNT);
    queue->count++;
    if (queue->count > g_arm_usb.stats.tx_high_watermark)
    {
        g_arm_usb.stats.tx_high_watermark = queue->count;
    }
}

/** @brief 完成后释放在途副本，空闲时立即取下一组；不等下一个采样周期。 */
static void arm_usb_pump_tx(void)
{
    ArmUsbTxQueue_t *queue = &g_arm_usb.tx_queue;
    taskENTER_CRITICAL();
    if (queue->complete_pending)
    {
        queue->complete_pending = false;
        if (queue->busy)
        {
            queue->busy = false;
            queue->in_flight_length = 0U;
            g_arm_usb.stats.tx_completed_count++;
        }
    }
    static uint32_t last_fast;
    uint32_t now = HAL_GetTick();
    bool fast = g_arm_usb.session.id && g_arm_usb.tx_data.arm.tcp_epoch && now-last_fast >=
        ARM_USB_WIRED_SAMPLE_MS;
    bool ready = !queue->busy && (fast || queue->count != 0U || g_arm_usb.stream.dirty) && !g_arm_usb.rx_queue.reset_pending;
    taskEXIT_CRITICAL();
    if (!ready) { return; }

    const ArmUsbTxGroup_t *group = &queue->groups[queue->read];
    bool history = queue->count != 0U;
    size_t length = 0U;
    ArmUsbStream_t *s = &g_arm_usb.stream;
    if (s->dirty)
    {
        length = ArmUsbMessages_EncodeProgress(g_arm_usb.session.id, s->segment, s->received,
            s->applied, s->phase, s->fault, g_arm_usb.session.rx_sequence, queue->in_flight, sizeof(queue->in_flight));
    }
    if (fast) {
        ArmTaskSnapshot_t *arm = &g_arm_usb.tx_data.arm;
        ArmTask_ReadSnapshot(arm);
        if (arm->tcp_epoch) {
            float q[7], dq[7];
            uint8_t valid = arm->enabled && arm->gripper.homed ? 255U : 0U;
            for (unsigned i=0; i<8; ++i) {
                if (i<7) { q[i]=arm->joint_feedback[i].angle_rad; dq[i]=arm->joint_feedback[i].velocity_rad_s; }
                if (!arm->joint_feedback[i].valid || arm->motor_error[i] != FAULT_NONE ||
                    arm->motor_link_state[i] != ARM_MOTOR_LINK_ENABLED) { valid &= (uint8_t)~(1U<<i); }
            }
            float torque[8];
            uint32_t received[8];
            for (unsigned i = 0; i < 8U; ++i) {
                torque[i] = arm->joint_feedback[i].torque_nm;
                received[i] = arm->joint_feedback[i].received_time_ms;
            }
            length += ArmUsbMessages_EncodeWiredState(arm->sample_time_ms, g_arm_usb.session.id, arm->tcp_epoch,
                arm->tcp_flags[0] | ARM_USB_HOST_LOAD_PHASE, valid, q, dq, arm->gripper.opening, torque, arm->motor_clock_ms, received,
                arm->tx_source_age_ms, arm->tx_completion_ms,
                g_arm_usb.session.rx_sequence, queue->in_flight + length, sizeof(queue->in_flight) - length);
            length += ArmUsbMessages_EncodeHostLoadState(arm->sample_time_ms, g_arm_usb.session.id, arm->tcp_epoch,
                arm->host_load_receipt, arm->host_load_valid, arm->host_load_limited,
                arm->host_load_applied, arm->host_load_base_motor, g_arm_usb.session.rx_sequence,
                queue->in_flight + length, sizeof(queue->in_flight) - length);
        }
    }
    if (!length && !history) { return; }
    if (history)
    {
        memcpy(queue->in_flight + length, group->bytes, group->length);
        length += group->length;
    }

    taskENTER_CRITICAL();
    if (!g_arm_usb.rx_queue.reset_pending)
    {
        queue->in_flight_length = (uint16_t)length;
        queue->busy = true;
        if (USB_TransmitPersistent(queue->in_flight, queue->in_flight_length))
        {
            if (fast) { last_fast = now; }
            s->dirty = false;
            if (history)
            {
                queue->read = (uint16_t)((queue->read + 1U) % ARM_USB_TX_GROUP_COUNT);
                queue->count--;
            }
            g_arm_usb.stats.tx_submitted_count++;
        }
        else
        {
            queue->busy = false;
            queue->in_flight_length = 0U;
            g_arm_usb.stats.tx_busy_count++;
        }
    }
    taskEXIT_CRITICAL();
}

/** @brief 单次处理接收、轨迹、采样和发送，随后任务可阻塞等待通知。 */
static void usb_task_step(void)
{
    uint32_t overflow = g_arm_usb.stats.rx_overflow_count;
    static uint32_t reported_overflow;
    uint32_t new_overflows = overflow - reported_overflow;
    reported_overflow = overflow;
    if (new_overflows != 0U && new_overflows < UINT32_C(0x80000000))
    {
        ArmFaultSystem_Report(0U, 0U, FaultCode_Make(FAULT_MODULE_USB, FAULT_PHASE_RECEIVE, FAULT_OBJECT_ALL, FAULT_CHECK_QUEUE, FAULT_CONDITION_FULL));
    }
    arm_usb_process_rx();
    arm_usb_run_stream(HAL_GetTick());
    /* 先处理完成并腾出待发位置，再判断本次采样是否真的溢出。 */
    arm_usb_pump_tx();
    arm_usb_sample(HAL_GetTick());
    arm_usb_pump_tx();
}

void UsbTask_Run(void)
{
    for (;;)
    {
        usb_task_step();
        /* CDC 通知立即唤醒；没有总线事件时也按周期检查反馈发布期限。 */
        const uint32_t wait_ms = g_arm_usb.tx_data.arm.tcp_epoch ? 1U : 10U;
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
    }
}
