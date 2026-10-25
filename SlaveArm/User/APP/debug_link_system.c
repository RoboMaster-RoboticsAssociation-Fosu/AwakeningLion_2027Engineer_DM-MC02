/** @file debug_link_system.c @brief UART7：COMTool 命名曲线上传与 JSON 调参请求分发。 */
#include "debug_link_system.h"

#include "Remote_Control.h"
#include "ins_types.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usart.h"
#include "debug_link_protocol.h"
#include "arm_task.h"
#include <string.h>

#ifndef DEBUG_LINK_ACTIVE_VIEW
#define DEBUG_LINK_ACTIVE_VIEW DEBUG_LINK_VIEW_ARM_CONTROL_ANGLES
#endif

#define DEBUG_LINK_RX_RING_BYTES 512U
#define DEBUG_LINK_DMA_RX_BYTES 256U
#define DEBUG_LINK_DMA_ALIGN __attribute__((aligned(32)))

/* 控制对比视图每轴两项，必须完整放入共享协议允许的单帧容量。 */
typedef char DebugLinkSystemValueCountCheck[
    (ARM_JOINT_COUNT * 2U <= DEBUG_LINK_MAX_VALUES) ? 1 : -1];

/** @brief DMA 连续收字节，ISR 搬入队列；ServiceTask 独占解析/编码和 RX 恢复。 */
static struct
{
    DebugLinkValue_t values[DEBUG_LINK_MAX_VALUES];
    char tx_frame[DEBUG_LINK_DATA_CAPACITY];
    DebugLinkParser_t parser;
    /* DMA2 可访问的 AXI SRAM，独立 32 字节对齐；本工程未开启 DCache。 */
    uint8_t dma_rx[DEBUG_LINK_DMA_RX_BYTES] DEBUG_LINK_DMA_ALIGN;
    uint16_t dma_position;
    uint8_t rx_ring[DEBUG_LINK_RX_RING_BYTES];
    volatile uint16_t rx_write;
    volatile uint16_t rx_read;
    volatile bool rx_fault;
    /* SWD 诊断：最后一次 HAL 串口错误位及错误回调次数，接收恢复时不清零。 */
    volatile uint32_t last_uart_error;
    volatile uint32_t uart_error_count;
    /* RX 启动/重启或 AbortReceive 失败次数；任务仅在临界区内累加。 */
    volatile uint32_t rx_restart_failure_count;
} g_debug_link_io;

/* 下发只绑定这八轴的 target_rad/kp/kd，不按任意名称写入内存。 */
static const char *const g_debug_link_joint_names[ARM_JOINT_COUNT] = {
    [ARM_JOINT_YAW] = "yaw", [ARM_JOINT_PITCH1] = "pitch1",
    [ARM_JOINT_ROLL1] = "roll1", [ARM_JOINT_PITCH2] = "pitch2",
    [ARM_JOINT_ROLL2] = "roll2", [ARM_JOINT_PITCH3] = "pitch3",
    [ARM_JOINT_ROLL3] = "roll3", [ARM_JOINT_GRIP] = "grip"
};

/** @brief 完整名称白名单映射；仅向 ArmTask 提交数值，不在串口任务执行运控。 */
static void debug_link_apply_command(const DebugLinkCommand_t *command)
{
    static const char *const suffixes[ARM_DEBUG_PARAMETER_COUNT] = {
        [ARM_DEBUG_TARGET_RAD] = "target_rad", [ARM_DEBUG_KP] = "kp", [ARM_DEBUG_KD] = "kd"
    };
    const char *separator;
    size_t joint_length;
    uint32_t joint;
    uint32_t parameter;

    if (strncmp(command->name, "arm.", 4U) != 0)
    {
        return;
    }
    separator = strchr(command->name + 4U, '.');
    if (separator == NULL)
    {
        return;
    }
    joint_length = (size_t)(separator - (command->name + 4U));
    for (joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        if ((strlen(g_debug_link_joint_names[joint]) != joint_length) ||
            (memcmp(command->name + 4U, g_debug_link_joint_names[joint], joint_length) != 0))
        {
            continue;
        }
        for (parameter = 0U; parameter < ARM_DEBUG_PARAMETER_COUNT; ++parameter)
        {
            if (strcmp(separator + 1U, suffixes[parameter]) == 0)
            {
                (void)ArmTask_SetDebugValue((ArmJoint_e)joint,
                    (ArmDebugParameter_e)parameter, command->value);
                return;
            }
        }
        return;
    }
}

void DebugLinkSystem_OnRxEvent(void)
{
    uint32_t remaining;
    uint16_t write_position;
    uint16_t position;

    if (g_debug_link_io.rx_fault || (huart7.RxState != HAL_UART_STATE_BUSY_RX))
    {
        return;
    }
    /* UART7 与 DMA2 Stream0 同优先级，不嵌套；读取实时 NDTR，避免迟到的
     * HT/TC 通知把先前 IDLE 已搬过的数据再次入队。保留半满/全满中断，
     * 连续无空闲的数据流也能在 DMA 绕回前搬运，不按每字节重新启动 RX。
     */
    remaining = __HAL_DMA_GET_COUNTER(huart7.hdmarx);
    if (remaining > DEBUG_LINK_DMA_RX_BYTES)
    {
        g_debug_link_io.rx_fault = true;
        return;
    }
    write_position = (uint16_t)((DEBUG_LINK_DMA_RX_BYTES - remaining) %
                                DEBUG_LINK_DMA_RX_BYTES);
    position = g_debug_link_io.dma_position;
    __DMB();
    while (position != write_position)
    {
        uint16_t next =
            (uint16_t)((g_debug_link_io.rx_write + 1U) % DEBUG_LINK_RX_RING_BYTES);
        if (next == g_debug_link_io.rx_read)
        {
            /* 队列满后整段流失效，任务恢复时继续按原规则丢弃至下一 LF。 */
            g_debug_link_io.rx_fault = true;
            return;
        }
        g_debug_link_io.rx_ring[g_debug_link_io.rx_write] = g_debug_link_io.dma_rx[position];
        position = (uint16_t)((position + 1U) % DEBUG_LINK_DMA_RX_BYTES);
        __DMB();
        g_debug_link_io.rx_write = next;
    }
    g_debug_link_io.dma_position = write_position;
}

void DebugLinkSystem_OnError(void)
{
    /* HAL 恢复会清除 ErrorCode；先保留现场，再由任务恢复 RX，不中止 TX。 */
    g_debug_link_io.last_uart_error = huart7.ErrorCode;
    g_debug_link_io.uart_error_count++;
    g_debug_link_io.rx_fault = true;
}

/** @brief 启动/恢复循环 DMA 并有限消费字节；上传忙时仍处理下发。 */
static void debug_link_process_rx(void)
{
    uint32_t budget;
    DebugLinkCommand_t command;

    if (g_debug_link_io.rx_fault)
    {
        /* DMA Abort 可能等待硬件退出，必须在临界区外执行；rx_fault 期间
         * ISR 不再入队，停止 RX 后再清理队列/解析器，不影响仍在上传的 TX。
         */
        if (HAL_UART_AbortReceive(&huart7) != HAL_OK)
        {
            taskENTER_CRITICAL();
            g_debug_link_io.rx_restart_failure_count++;
            taskEXIT_CRITICAL();
            return;
        }
        taskENTER_CRITICAL();
        g_debug_link_io.rx_read = g_debug_link_io.rx_write;
        g_debug_link_io.parser.used = 0U;
        g_debug_link_io.parser.discarding = true;
        g_debug_link_io.dma_position = 0U;
        g_debug_link_io.rx_fault = false;
        taskEXIT_CRITICAL();
    }
    if (!g_debug_link_io.rx_fault && (huart7.RxState == HAL_UART_STATE_READY))
    {
        if (HAL_UARTEx_ReceiveToIdle_DMA(&huart7, g_debug_link_io.dma_rx,
                                        DEBUG_LINK_DMA_RX_BYTES) != HAL_OK)
        {
            taskENTER_CRITICAL();
            g_debug_link_io.rx_restart_failure_count++;
            g_debug_link_io.rx_fault = true;
            taskEXIT_CRITICAL();
        }
    }

    for (budget = 0U; budget < DEBUG_LINK_RX_RING_BYTES; ++budget)
    {
        uint8_t byte;
        taskENTER_CRITICAL();
        if (g_debug_link_io.rx_fault || (g_debug_link_io.rx_read == g_debug_link_io.rx_write))
        {
            taskEXIT_CRITICAL();
            break;
        }
        byte = g_debug_link_io.rx_ring[g_debug_link_io.rx_read];
        g_debug_link_io.rx_read =
            (uint16_t)((g_debug_link_io.rx_read + 1U) % DEBUG_LINK_RX_RING_BYTES);
        taskEXIT_CRITICAL();
        if (DebugLinkProtocol_PushByte(&g_debug_link_io.parser, byte, &command))
        {
            debug_link_apply_command(&command);
        }
    }
}

/* 名称按明确的关节枚举绑定，调整发送顺序不会改变接收端的变量含义。 */
static const char *const g_debug_link_feedback_names[ARM_JOINT_COUNT] = {
    [ARM_JOINT_YAW] = "arm.yaw.feedback_rad",
    [ARM_JOINT_PITCH1] = "arm.pitch1.feedback_rad",
    [ARM_JOINT_ROLL1] = "arm.roll1.feedback_rad",
    [ARM_JOINT_PITCH2] = "arm.pitch2.feedback_rad",
    [ARM_JOINT_ROLL2] = "arm.roll2.feedback_rad",
    [ARM_JOINT_PITCH3] = "arm.pitch3.feedback_rad",
    [ARM_JOINT_ROLL3] = "arm.roll3.feedback_rad",
    [ARM_JOINT_GRIP] = "arm.grip.feedback_rad"
};

static const char *const g_debug_link_target_names[ARM_JOINT_COUNT] = {
    [ARM_JOINT_YAW] = "arm.yaw.applied_target_rad",
    [ARM_JOINT_PITCH1] = "arm.pitch1.applied_target_rad",
    [ARM_JOINT_ROLL1] = "arm.roll1.applied_target_rad",
    [ARM_JOINT_PITCH2] = "arm.pitch2.applied_target_rad",
    [ARM_JOINT_ROLL2] = "arm.roll2.applied_target_rad",
    [ARM_JOINT_PITCH3] = "arm.pitch3.applied_target_rad",
    [ARM_JOINT_ROLL3] = "arm.roll3.applied_target_rad",
    [ARM_JOINT_GRIP] = "arm.grip.applied_target_rad"
};

static const char *const g_debug_link_state_names[ARM_JOINT_COUNT] = {
    [ARM_JOINT_YAW] = "arm.yaw.link_state",
    [ARM_JOINT_PITCH1] = "arm.pitch1.link_state",
    [ARM_JOINT_ROLL1] = "arm.roll1.link_state",
    [ARM_JOINT_PITCH2] = "arm.pitch2.link_state",
    [ARM_JOINT_ROLL2] = "arm.roll2.link_state",
    [ARM_JOINT_PITCH3] = "arm.pitch3.link_state",
    [ARM_JOINT_ROLL3] = "arm.roll3.link_state",
    [ARM_JOINT_GRIP] = "arm.grip.link_state"
};

/* 以下视图函数由持有快照临界区的 ServiceTask 调用，只复制名称和数值。 */

/** @brief 采集八轴反馈角，不改变驱动反馈及其单位。 */
static size_t debug_link_build_arm_joint_angles(void)
{
    uint32_t index;

    for (index = 0U; index < ARM_JOINT_COUNT; ++index)
    {
        g_debug_link_io.values[index].name = g_debug_link_feedback_names[index];
        g_debug_link_io.values[index].value = g_arm_task.joint_feedback[index].angle_rad;
    }
    return ARM_JOINT_COUNT;
}

/** @brief 采集八轴链路状态，保留原有 0..5 枚举含义。 */
static size_t debug_link_build_arm_motor_link_state(void)
{
    uint32_t index;

    for (index = 0U; index < ARM_JOINT_COUNT; ++index)
    {
        g_debug_link_io.values[index].name = g_debug_link_state_names[index];
        g_debug_link_io.values[index].value = (float)g_arm_task.motor_link_state[index];
    }
    return ARM_JOINT_COUNT;
}

/** @brief 逐轴采集反馈角和实际下发目标角，名称明确区分观测与已下发值。 */
static size_t debug_link_build_arm_control_angles(void)
{
    uint32_t index;

    for (index = 0U; index < ARM_JOINT_COUNT; ++index)
    {
        g_debug_link_io.values[index * 2U].name = g_debug_link_feedback_names[index];
        g_debug_link_io.values[index * 2U].value = g_arm_task.joint_feedback[index].angle_rad;
        g_debug_link_io.values[index * 2U + 1U].name = g_debug_link_target_names[index];
        g_debug_link_io.values[index * 2U + 1U].value =
            g_arm_task.control.applied_target_rad[index];
    }
    return ARM_JOINT_COUNT * 2U;
}

/** @brief 采集 DBUS 模拟量，保留有符号、去中心后的原始数值。 */
static size_t debug_link_build_remote_input(void)
{
    static const char *const names[] = {
        "remote.ch0", "remote.ch1", "remote.ch2", "remote.ch3", "remote.iw"
    };
    uint32_t index;

    for (index = 0U; index < 4U; ++index)
    {
        g_debug_link_io.values[index].name = names[index];
        g_debug_link_io.values[index].value = (float)remote_ctrl.rc.ch[index];
    }
    g_debug_link_io.values[4].name = names[4];
    g_debug_link_io.values[4].value = (float)remote_ctrl.rc.iw;
    return 5U;
}

/** @brief 采集 INS 姿态、XYZ 角速度和加速度，单位保存在名称后缀中。 */
static size_t debug_link_build_ins_attitude(void)
{
    static const char *const names[] = {
        "ins.roll_rad", "ins.pitch_rad", "ins.yaw_rad",
        "ins.gyro_x_rad_s", "ins.gyro_y_rad_s", "ins.gyro_z_rad_s",
        "ins.accel_x_m_s2", "ins.accel_y_m_s2", "ins.accel_z_m_s2"
    };
    uint32_t index;

    for (index = 0U; index < 9U; ++index)
    {
        g_debug_link_io.values[index].name = names[index];
    }
    g_debug_link_io.values[0].value = INS.Roll;
    g_debug_link_io.values[1].value = INS.Pitch;
    g_debug_link_io.values[2].value = INS.Yaw;
    for (index = 0U; index < 3U; ++index)
    {
        g_debug_link_io.values[3U + index].value = INS.Gyro[index];
        g_debug_link_io.values[6U + index].value = INS.Accel[index];
    }
    return 9U;
}

void DebugLinkSystem_Step(void)
{
    size_t count = 0U;
    size_t length;
    uint32_t sample_time_ms;

    debug_link_process_rx();
    /* 只查 TX 状态；HAL_UART_GetState 会合并 BUSY_RX，不能用于双向收发。 */
    if (huart7.gState != HAL_UART_STATE_READY)
    {
        return;
    }

    taskENTER_CRITICAL();
    sample_time_ms = HAL_GetTick();
    switch ((DebugLinkView_e)DEBUG_LINK_ACTIVE_VIEW)
    {
        case DEBUG_LINK_VIEW_ARM_JOINT_ANGLES:
            count = debug_link_build_arm_joint_angles();
            break;
        case DEBUG_LINK_VIEW_ARM_MOTOR_LINK_STATE:
            count = debug_link_build_arm_motor_link_state();
            break;
        case DEBUG_LINK_VIEW_ARM_CONTROL_ANGLES:
            count = debug_link_build_arm_control_angles();
            break;
        case DEBUG_LINK_VIEW_REMOTE_INPUT:
            count = debug_link_build_remote_input();
            break;
        case DEBUG_LINK_VIEW_INS_ATTITUDE:
            count = debug_link_build_ins_attitude();
            break;
        default:
            /* 无有效视图就不编码/发送，避免将残留快照当作本帧数据。 */
            break;
    }
    taskEXIT_CRITICAL();
    if (count == 0U)
    {
        return;
    }

    /* 浮点格式化在临界区外执行；非有限值或其他编码失败时不发送半帧。 */
    length = DebugLinkProtocol_EncodeData(g_debug_link_io.values, count, sample_time_ms,
                                         g_debug_link_io.tx_frame,
                                         sizeof(g_debug_link_io.tx_frame));
    if (length != 0U)
    {
        (void)HAL_UART_Transmit_IT(&huart7, (uint8_t *)g_debug_link_io.tx_frame,
                                   (uint16_t)length);
    }
}
