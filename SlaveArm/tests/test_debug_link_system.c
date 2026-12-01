/**
 * @file test_debug_link_system.c
 * @brief 主机验证真实上传入口的快照、忙状态和持久发送缓冲。
 * @note 生产函数原样包含；只有硬件/任务边界和 ArmTask 发布者由主机提供。
 */
#include "debug_link_system.h"
#include "debug_link_protocol.h"
#include "Remote_Control.h"
#include "ins_types.h"
#include "arm_joint_enum.inc"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* BEGIN host-only producer/HAL/RTOS boundary. Never register this source in
 * firmware. Retire these replacements if the host regression is removed.
 */
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
typedef enum { HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_TX, HAL_UART_STATE_BUSY_RX } HAL_UART_StateTypeDef;
typedef struct { uint32_t remaining; } DMA_HandleTypeDef;
typedef struct
{
    HAL_UART_StateTypeDef gState;
    HAL_UART_StateTypeDef RxState;
    uint32_t ErrorCode;
    DMA_HandleTypeDef *hdmarx;
} UART_HandleTypeDef;
#define HAL_UART_ERROR_NONE 0U
#define __HAL_DMA_GET_COUNTER(dma) ((dma)->remaining)
#define __DMB() ((void)0)

static ArmTaskSnapshot_t published_snapshot;
Remote_Info_t remote_ctrl;
INS_t INS;
static UART_HandleTypeDef huart7;
/* Host-only RTOS boundary used by the production fault queue. */
void vPortEnterCritical(void) {}
void vPortExitCritical(void) {}
static uint32_t time_ms = 123U;
static unsigned int critical_depth;
static unsigned int snapshots;
static unsigned int encodes;
static unsigned int send_attempts;
static bool change_feedback_after_snapshot = true;
static uint8_t *in_flight;
static uint16_t in_flight_length;
static HAL_StatusTypeDef send_status = HAL_OK;
static HAL_StatusTypeDef receive_status = HAL_OK;
static HAL_StatusTypeDef abort_status = HAL_OK;
static uint8_t *receive_dma;
static uint16_t receive_dma_length;
static uint16_t hardware_dma_position;
static DMA_HandleTypeDef receive_dma_handle;
static unsigned int receive_attempts;
static bool snapshot_taken;

/** @brief 模拟反馈发布的互斥边界，记录每次完整快照。 */
static void test_enter_critical(void)
{
    assert(critical_depth < 2U);
    ++critical_depth;
}

/** @brief 解锁时模拟发布者立即更新，编码必须仍使用刚才的快照。 */
static void test_exit_critical(void)
{
    assert(critical_depth != 0U);
    --critical_depth;
    if ((critical_depth == 0U) && change_feedback_after_snapshot && snapshot_taken)
    {
        published_snapshot.joint_feedback[0].angle_rad = 999.0f;
        change_feedback_after_snapshot = false;
    }
}

#define taskENTER_CRITICAL() test_enter_critical()
#define taskEXIT_CRITICAL() test_exit_critical()

/** @brief 时间戳与本次数值在同一个临界区内采集。 */
static uint32_t HAL_GetTick(void)
{
    assert(critical_depth == 1U);
    ++snapshots;
    snapshot_taken = true;
    return time_ms;
}

/** @brief 只替代 RX 硬件边界；测试字节交给真实组帧器和名称映射。 */
static HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *data,
                                                    uint16_t length)
{
    assert(critical_depth == 0U);
    assert(uart == &huart7 && length == 256U);
    assert(uart->RxState == HAL_UART_STATE_READY);
    ++receive_attempts;
    uart->ErrorCode = HAL_UART_ERROR_NONE;
    if (receive_status == HAL_OK)
    {
        receive_dma = data;
        receive_dma_length = length;
        hardware_dma_position = 0U;
        receive_dma_handle.remaining = length;
        uart->hdmarx = &receive_dma_handle;
        uart->RxState = HAL_UART_STATE_BUSY_RX;
    }
    return receive_status;
}

/** @brief RX 恢复不得修改 TX 状态或发送缓冲。 */
static HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart)
{
    assert(critical_depth == 0U);
    assert(uart == &huart7);
    if (abort_status == HAL_OK)
    {
        uart->RxState = HAL_UART_STATE_READY;
    }
    return abort_status;
}

/** @brief Replace only the observation publisher; the real DebugLink owns all command parsing/storage. */
static void ArmTask_ReadSnapshot(ArmTaskSnapshot_t *snapshot)
{
    taskENTER_CRITICAL();
    *snapshot = published_snapshot;
    taskEXIT_CRITICAL();
}

/** @brief 保留真实发送指针直到完成，以发现局部缓冲或忙时覆盖。 */
static HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,
                                            uint8_t *data, uint16_t length)
{
    assert(critical_depth == 0U);
    assert(uart == &huart7);
    assert(uart->gState == HAL_UART_STATE_READY);
    ++send_attempts;
    if (send_status == HAL_OK)
    {
        in_flight = data;
        in_flight_length = length;
        uart->gState = HAL_UART_STATE_BUSY_TX;
    }
    return send_status;
}

size_t __real_DebugLinkProtocol_EncodeData(const DebugLinkValue_t *values, size_t count,
                                          uint32_t stamp, char *output, size_t capacity);

/** @brief 断言锁外编码后调用真实 codec，禁止以测试编码器代替生产实现。 */
size_t __wrap_DebugLinkProtocol_EncodeData(const DebugLinkValue_t *values, size_t count,
                                          uint32_t stamp, char *output, size_t capacity)
{
    assert(critical_depth == 0U);
    ++encodes;
    return __real_DebugLinkProtocol_EncodeData(values, count, stamp, output, capacity);
}
/* END host-only producer/HAL/RTOS boundary. */

#include "debug_link_system_production.inc"

/** @brief 各视图使用不同的已知值，供 Python 按名称独立核对全部变量。 */
static void populate_feedback(void)
{
    uint32_t index;

    for (index = 0U; index < ARM_JOINT_COUNT; ++index)
    {
        published_snapshot.joint_feedback[index].angle_rad = (float)index + 0.125f;
        published_snapshot.motor_feedback[index].angle_rad = (float)index + 10.5f;
        published_snapshot.applied_target_rad[index] = (float)index + 0.25f;
        published_snapshot.motor_link_state[index] = (ArmMotorLinkState_e)(index % 6U);
    }
    for (index = 0U; index < 4U; ++index)
    {
        remote_ctrl.rc.ch[index] = (int16_t)((int32_t)index * 100 - 200);
    }
    remote_ctrl.rc.iw = -330;
    INS.Roll = 0.25f;
    INS.Pitch = -0.5f;
    INS.Yaw = 1.0f;
    for (index = 0U; index < 3U; ++index)
    {
        INS.Gyro[index] = (float)index + 0.5f;
        INS.Accel[index] = (float)index + 10.25f;
    }
}

/** @brief 模拟 DMA 硬件写入、HT/TC 和末尾 IDLE；不直接触碰生产队列或 parser。 */
static void inject_bytes(const char *bytes, size_t length)
{
    size_t index;
    for (index = 0U; index < length; ++index)
    {
        assert(receive_dma != NULL && huart7.RxState == HAL_UART_STATE_BUSY_RX);
        receive_dma[hardware_dma_position] = (uint8_t)bytes[index];
        hardware_dma_position = (uint16_t)((hardware_dma_position + 1U) % receive_dma_length);
        receive_dma_handle.remaining = (uint32_t)receive_dma_length - hardware_dma_position;
        if ((hardware_dma_position == receive_dma_length / 2U) ||
            (hardware_dma_position == 0U))
        {
            DebugLinkSystem_OnRxEvent();
        }
    }
    DebugLinkSystem_OnRxEvent();
}

/** @brief Take the same one-shot input contract used by InputTask without changing permission. */
static ArmTaskCommand_t take_updates(bool freeze)
{
    ArmTaskCommand_t command = {0};
    command.enabled = true;
    command.freeze_targets = freeze;
    DebugLinkSystem_TakeArmCommand(&command);
    assert(command.enabled && (command.freeze_targets == freeze));
    return command;
}

/** @brief Actual command mapping/mailbox plus UART busy, DMA wrap and damaged-stream recovery. */
static void test_receive(void)
{
    static const char *const joints[] = {"yaw", "pitch1", "roll1", "pitch2", "roll2", "pitch3", "roll3", "grip"};
    static const char *const parameters[] = {"target_rad", "kp", "kd"};
    static const char command[] = "{\"type\":\"set\",\"name\":\"arm.yaw.target_rad\",\"value\":0.5}\n";
    static const char invalid[] =
        "{\"type\":\"set\",\"name\":\"arm.yaw.enabled\",\"value\":1}\n"
        "{\"type\":\"set\",\"name\":\"arm.yaw.kp.extra\",\"value\":1}\n"
        "{\"type\":\"set\",\"name\":\"arm.yaw2.kp\",\"value\":1}\n"
        "{\"type\":\"set\",\"name\":\"arm.YAW.kp\",\"value\":1}\n"
        "{\"type\":\"set\",\"name\":\"arm.yaw.set_zero\",\"value\":0}\n"
        "{\"type\":\"set\",\"name\":\"arm.yaw.kp\",\"value\":1e100}\n";
    char line[128], overflow[520], continuous[480];
    unsigned int joint, parameter;
    ArmTaskCommand_t update;
    HAL_UART_StateTypeDef original = huart7.gState;

    huart7.gState = HAL_UART_STATE_BUSY_TX;
    DebugLinkSystem_TakeArmCommand(NULL);
    inject_bytes(command, 17U); DebugLinkSystem_Step();
    update = take_updates(false); assert(update.target_update_mask == 0U);
    inject_bytes(command + 17U, sizeof(command) - 1U - 17U); DebugLinkSystem_Step();
    update = take_updates(false);
    assert(update.target_update_mask == 1U && update.joint_target_rad[0] == 0.5f);
    update = take_updates(false); assert(update.target_update_mask == 0U);
    for (joint = 0U; joint < 8U; ++joint)
    {
        uint8_t bit = (uint8_t)(1U << joint);
        for (parameter = 0U; parameter < 3U; ++parameter)
        {
            int length = snprintf(line, sizeof(line),
                "{\"name\":\"arm.%s.%s\",\"value\":-1.25,\"type\":\"set\"}\r\n", joints[joint], parameters[parameter]);
            assert(length > 0 && (size_t)length < sizeof(line));
            inject_bytes(line, (size_t)length); inject_bytes(line, (size_t)length);
            DebugLinkSystem_Step(); update = take_updates(false);
            assert(update.target_update_mask == (parameter == 0U ? bit : 0U));
            assert(update.kp_update_mask == (parameter == 1U ? bit : 0U));
            assert(update.kd_update_mask == (parameter == 2U ? bit : 0U));
            if (parameter == 0U) { assert(update.joint_target_rad[joint] == -1.25f); }
            if (parameter == 1U) { assert(update.mit_gain[joint].kp == -1.25f); }
            if (parameter == 2U) { assert(update.mit_gain[joint].kd == -1.25f); }
        }
        (void)snprintf(line, sizeof(line), "{\"type\":\"set\",\"name\":\"arm.%s.set_zero\",\"value\":1}\n", joints[joint]);
        inject_bytes(line, strlen(line)); inject_bytes(line, strlen(line)); DebugLinkSystem_Step();
        update = take_updates(false); assert(update.zero_request_mask == bit);
        update = take_updates(false); assert(update.zero_request_mask == 0U);
    }
    /* Continuous RX crosses HT/TC and wrap; duplicate notifications do not replay bytes. */
    for (joint = 0U; joint < 8U; ++joint) { memcpy(continuous + joint * (sizeof(command) - 1U), command, sizeof(command) - 1U); }
    inject_bytes(continuous, 8U * (sizeof(command) - 1U));
    DebugLinkSystem_OnRxEvent(); DebugLinkSystem_OnRxEvent(); DebugLinkSystem_Step();
    update = take_updates(false); assert(update.target_update_mask == 1U && receive_attempts == 1U);
    inject_bytes(invalid, sizeof(invalid) - 1U); DebugLinkSystem_Step(); update = take_updates(false);
    assert((update.target_update_mask | update.kp_update_mask | update.kd_update_mask | update.zero_request_mask) == 0U);

    memset(overflow, 'x', 200U); overflow[200] = '\n';
    inject_bytes(overflow, 201U); inject_bytes(command, sizeof(command) - 1U); DebugLinkSystem_Step();
    update = take_updates(false); assert(update.target_update_mask == 1U);
    inject_bytes(command, 17U); DebugLinkSystem_Step();
    memset(overflow, 'x', sizeof(overflow)); inject_bytes(overflow, sizeof(overflow)); DebugLinkSystem_Step();
    inject_bytes(command, sizeof(command) - 1U); DebugLinkSystem_Step();
    update = take_updates(false); assert(update.target_update_mask == 0U);
    inject_bytes(command, sizeof(command) - 1U); DebugLinkSystem_Step();
    update = take_updates(false); assert(update.target_update_mask == 1U);

    inject_bytes(command, sizeof(command) - 2U); huart7.ErrorCode = 0x0AU;
    DebugLinkSystem_OnError(); inject_bytes("\n", 1U);
    abort_status = HAL_ERROR; DebugLinkSystem_Step();
    assert(g_debug_link_io.rx_restart_failure_count == 1U);
    abort_status = HAL_OK; receive_status = HAL_ERROR; DebugLinkSystem_Step();
    assert(g_debug_link_io.rx_restart_failure_count == 2U);
    receive_status = HAL_OK; DebugLinkSystem_Step(); inject_bytes("\n", 1U);
    inject_bytes(command, sizeof(command) - 1U); DebugLinkSystem_Step();
    update = take_updates(false); assert(update.target_update_mask == 1U);
    assert(g_debug_link_io.last_uart_error == 0x0AU && g_debug_link_io.uart_error_count == 1U);
    huart7.ErrorCode = 0x04U; DebugLinkSystem_OnError(); receive_status = HAL_ERROR; DebugLinkSystem_Step();
    assert(g_debug_link_io.rx_restart_failure_count == 3U);
    receive_status = HAL_OK; DebugLinkSystem_Step(); inject_bytes("\n", 1U);
    inject_bytes(command, sizeof(command) - 1U); DebugLinkSystem_Step();
    update = take_updates(true); assert(update.target_update_mask == 0U);
    inject_bytes(command, sizeof(command) - 1U); DebugLinkSystem_Step();
    update = take_updates(false); assert(update.target_update_mask == 0U);
    inject_bytes(command, sizeof(command) - 1U); DebugLinkSystem_Step();
    update = take_updates(false); assert(update.target_update_mask == 1U);
    assert(g_debug_link_io.last_uart_error == 0x04U && g_debug_link_io.uart_error_count == 2U);
    assert(huart7.gState == HAL_UART_STATE_BUSY_TX);
    huart7.gState = original;
}

/** @brief 全部有效/无效视图、忙时跳过、HAL 失败重试和非有限快照拒绝。 */
int main(void)
{
    char saved[DEBUG_LINK_DATA_CAPACITY];
    bool valid = (DEBUG_LINK_ACTIVE_VIEW == DEBUG_LINK_VIEW_ARM_JOINT_ANGLES) ||
        (DEBUG_LINK_ACTIVE_VIEW == DEBUG_LINK_VIEW_ARM_MOTOR_LINK_STATE) ||
        (DEBUG_LINK_ACTIVE_VIEW == DEBUG_LINK_VIEW_ARM_CONTROL_ANGLES) ||
        (DEBUG_LINK_ACTIVE_VIEW == DEBUG_LINK_VIEW_REMOTE_INPUT) ||
        (DEBUG_LINK_ACTIVE_VIEW == DEBUG_LINK_VIEW_INS_ATTITUDE);

    populate_feedback();
    DebugLinkSystem_Step();
    assert(critical_depth == 0U);
    assert(huart7.RxState == HAL_UART_STATE_BUSY_RX);
    test_receive();
    if (!valid)
    {
        assert(send_attempts == 0U && encodes == 0U);
        return 0;
    }
    assert(send_attempts == 1U && encodes == 1U && snapshots == 1U);
    assert(in_flight != NULL && in_flight_length > 0U);
    assert(in_flight[in_flight_length - 1U] == (uint8_t)'\n');
    assert(in_flight[in_flight_length] == 0U);
    assert(fwrite(in_flight, 1U, in_flight_length, stdout) == in_flight_length);
    memcpy(saved, in_flight, (size_t)in_flight_length + 1U);

    time_ms = 456U;
    DebugLinkSystem_Step();
    assert(send_attempts == 1U && encodes == 1U && snapshots == 1U);
    assert(memcmp(saved, in_flight, (size_t)in_flight_length + 1U) == 0);

    huart7.gState = HAL_UART_STATE_READY;
    send_status = HAL_BUSY;
    DebugLinkSystem_Step();
    assert(send_attempts == 2U && huart7.gState == HAL_UART_STATE_READY);
    send_status = HAL_ERROR;
    DebugLinkSystem_Step();
    assert(send_attempts == 3U && huart7.gState == HAL_UART_STATE_READY);
    send_status = HAL_OK;
    DebugLinkSystem_Step();
    assert(send_attempts == 4U && huart7.gState == HAL_UART_STATE_BUSY_TX);

    if ((DEBUG_LINK_ACTIVE_VIEW == DEBUG_LINK_VIEW_ARM_JOINT_ANGLES) ||
        (DEBUG_LINK_ACTIVE_VIEW == DEBUG_LINK_VIEW_ARM_CONTROL_ANGLES) ||
        (DEBUG_LINK_ACTIVE_VIEW == DEBUG_LINK_VIEW_INS_ATTITUDE))
    {
        huart7.gState = HAL_UART_STATE_READY;
        published_snapshot.joint_feedback[0].angle_rad = NAN;
        published_snapshot.motor_feedback[0].angle_rad = NAN;
        INS.Accel[2] = NAN;
        DebugLinkSystem_Step();
        assert(send_attempts == 4U && huart7.gState == HAL_UART_STATE_READY);
    }
    assert(critical_depth == 0U);
    return 0;
}
