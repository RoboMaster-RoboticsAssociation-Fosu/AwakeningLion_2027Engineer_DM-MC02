/**
 * @file input_task.c
 * @brief 遥控许可及所选输入来源 → 统一机械臂控制命令；USART10 始终由本任务调度。
 *
 * @note 从臂遥控操作（实体遥控与网页遥控共用）：
 *       - 使能：遥控在线时，将 SW2 拨到上位。重新使能只恢复当前位置保持，旧动作不重放。
 *       - 失能：将 SW2 拨到下位，退出当前本地动作并停止电机驱动。
 *       - 整臂回零：已使能，SW2 上、SW1 下，IW 从中间拨过下边缘，执行 initial 零点姿态。
 *       - 手扶 HOLD：已使能，SW2 中、SW1 下，拨动或回中 IW 产生边沿后进入手扶。
 *       - 夹爪归零：已使能，SW2 中、SW1 中，IW 从中间拨过任一端边缘，只启动夹爪 HOME。
 *         手臂模式保持，夹爪 HOME 内的 Roll3 回平仍按夹爪流程执行。
 *       - 夹爪开合：已使能、夹爪已归零且未在执行 HOME 时，可用 CH1 调开度。
 *         正值张开，负值闭合，杆量决定开合速度，满杆请求最大速度，回中保持目标开度。
 *         失能、掉线、切换遥控来源或触发本地 HOME 后，CH1 须重新回中才能再次输入。
 *       - 遥控掉线时撤销旧动作并保持承重。换源后须重新上拨才允许新动作，实体 SW2 真实下位优先失能。
 */
#include "input_task.h"
#include "board_link_system.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx_hal.h"
#include "rc_system.h"
#include <math.h>
#if ARM_INPUT_SOURCE == ARM_INPUT_SOURCE_DEBUG_LINK
#include "debug_link_system.h"
#else
#include "usb_task.h"
#endif

static InputTask_t g_input_task = {.locked = true};

void InputTask_Run(void)
{
    TickType_t wake_time = xTaskGetTickCount();
    Remote_EdgeCursor_Init(&g_input_task.remote_edge_cursor);

    for (;;)
    {
        uint32_t sw2_edges;
        uint32_t iw_edges;
        bool ready;
        uint8_t sw1;
        uint8_t sw2;
        int16_t ch1;

        RcSystem_Process();
        const bool was_rearming = g_input_task.remote_source.rearm_required;
        RcSystem_ReadSourceStatus(&g_input_task.remote_source);
        const bool source_changed = g_input_task.remote_source.source != RC_SOURCE_NONE &&
            g_input_task.remote_source.generation != g_input_task.source_generation;
        if (source_changed)
        {
            g_input_task.source_generation = g_input_task.remote_source.generation;
            /* 来源切换撤销动作许可，已经使能的驱动仍须托住机械臂。 */
            g_input_task.handover_hold = !g_input_task.locked;
            g_input_task.hand_guiding = false;
            g_input_task.gripper_stick_ready = false;
            g_input_task.local_pose = ARM_LOCAL_POSE_NONE;
            Remote_EdgeCursor_Init(&g_input_task.remote_edge_cursor);
        }
        /* Sample the edge cursor and live switch together so a DMA update cannot
         * mix a pending UP edge with a different sample's switch position. */
        taskENTER_CRITICAL();
        Remote_EdgeCursor_Poll(&g_input_task.remote_edge_cursor);
        sw2_edges = g_input_task.remote_edge_cursor.switch_edges[REMOTE_SWITCH_SW2];
        iw_edges = g_input_task.remote_edge_cursor.iw_edges;
        ready = (RcSystem_IsReady() != 0U) && !remote_ctrl.rc_lost &&
            !g_input_task.remote_source.rearm_required;
        sw2 = remote_ctrl.rc.s[REMOTE_SWITCH_SW2];
        sw1 = remote_ctrl.rc.s[REMOTE_SWITCH_SW1];
        ch1 = remote_ctrl.rc.ch[1];
        taskEXIT_CRITICAL();
        bool was_locked = g_input_task.locked || g_input_task.handover_hold;
        /* 等待新来源的真实下拨时，RcSystem 对外发布的是合成下位。
         * 网页接管时初始下位只建基准；实体遥控已确认的下位始终优先失能。 */
        bool confirmed_down = ready && sw2 == RC_SW_DOWN &&
            (!g_input_task.handover_hold || g_input_task.remote_source.source == RC_SOURCE_PHYSICAL ||
             (was_rearming && !source_changed));
        if (confirmed_down || RC_SWITCH_MOVED_TO_DOWN(sw2_edges))
        {
            g_input_task.locked = true;
            g_input_task.handover_hold = false;
        }
        else if (ready && RC_SWITCH_MOVED_TO_UP(sw2_edges) && !source_changed)
        {
            g_input_task.locked = false;
            g_input_task.handover_hold = false;
        }
        ready = ready && !g_input_task.handover_hold;
        g_input_task.arm_command.enabled = !g_input_task.locked;
        g_input_task.arm_command.freeze_targets = !ready && !g_input_task.locked;
#if ARM_INPUT_SOURCE == ARM_INPUT_SOURCE_DEBUG_LINK
        DebugLinkSystem_TakeArmCommand(&g_input_task.arm_command);
#else
        UsbTask_TakeArmCommand(&g_input_task.arm_command, HAL_GetTick());
#endif
        const bool tcp_switch = ready && !source_changed && !g_input_task.locked &&
            sw2 == RC_SW_MID && sw1 == RC_SW_UP;
        if (!tcp_switch) { g_input_task.tcp_epoch = 0; }
        else if (!g_input_task.tcp_epoch && !was_locked && iw_edges != RC_IW_EDGE_NONE) {
            uint32_t tick = HAL_GetTick();
            g_input_task.tcp_epoch = tick ? tick : 1U;
            g_input_task.hand_guiding = false;
            g_input_task.local_pose = ARM_LOCAL_POSE_NONE;
        }
        g_input_task.arm_command.tcp_epoch = g_input_task.tcp_epoch;
        /* 新控制请求优先接管，心跳和普通参数调节不会切换控制模式。 */
        if (!ready || g_input_task.locked ||
            g_input_task.arm_command.application_request_update ||
            g_input_task.arm_command.target_update_mask != 0U ||
            g_input_task.arm_command.zero_request_mask != 0U)
        {
            g_input_task.hand_guiding = false;
            g_input_task.local_pose = ARM_LOCAL_POSE_NONE;
        }
        else if (!was_locked && sw2 == RC_SW_UP && sw1 == RC_SW_DOWN &&
                 (iw_edges & RC_IW_EDGE_ENTER_DOWN) != 0U)
        {
            /* 使能帧只恢复保持，随后新的 IW 下边缘才启动姿态动作。 */
            g_input_task.local_pose = ARM_LOCAL_POSE_INITIAL;
            g_input_task.arm_command.local_pose_start = true;
            g_input_task.hand_guiding = false;
        }
        else if (!was_locked && sw2 == RC_SW_MID && sw1 == RC_SW_DOWN && iw_edges != RC_IW_EDGE_NONE)
        {
            g_input_task.hand_guiding = true;
            g_input_task.local_pose = ARM_LOCAL_POSE_NONE;
        }
        else if (!was_locked && sw2 == RC_SW_MID && sw1 == RC_SW_MID &&
                 (iw_edges & (RC_IW_EDGE_ENTER_UP | RC_IW_EDGE_ENTER_DOWN)) != 0U)
        {
            /* 只触发夹爪 HOME，手臂模式继续保持当前选择。 */
            g_input_task.arm_command.gripper_home_start = true;
        }
        g_input_task.arm_command.hand_guiding = g_input_task.hand_guiding;
        g_input_task.arm_command.local_pose = g_input_task.local_pose;
        bool ch1_centered = ch1 > -(int16_t)RC_CH_DEADZONE && ch1 < (int16_t)RC_CH_DEADZONE;
        if (!ready || g_input_task.locked || g_input_task.arm_command.gripper_home_start)
        {
            g_input_task.gripper_stick_ready = false;
        }
        else if (ch1_centered)
        {
            g_input_task.gripper_stick_ready = true;
        }
        g_input_task.arm_command.gripper_stick = g_input_task.gripper_stick_ready && !ch1_centered
            ? fminf(1.0f, fmaxf(-1.0f, (float)ch1 / (float)RC_CH_VALUE_MAX)) : 0.0f;
        if (g_input_task.tcp_epoch) {
            /* 上位机控制模式仅接收普通定时轨迹、夹爪开度和 STOP。CH1 不争用开度参考。 */
            ArmTaskCommand_t *cmd = &g_input_task.arm_command;
            bool stop = cmd->application_stop && cmd->gripper_request_update &&
                cmd->gripper_request.action == ARM_GRIPPER_STOP;
            bool opening = cmd->gripper_request_update && cmd->gripper_request.action == ARM_GRIPPER_OPENING &&
                (cmd->target_update_mask & 0x7FU) == 0U;
            if (!cmd->application_timed_reference && !stop && !opening)
            {
                cmd->application_request_update = false;
                cmd->target_update_mask = 0U;
                cmd->gripper_request_update = false;
            }
            cmd->zero_request_mask = cmd->kp_update_mask = cmd->kd_update_mask = 0U;
            cmd->torque_mode_update = false;
            cmd->gripper_stick = 0.0f;
        }
        ArmTask_Notify(&g_input_task.arm_command);
        /* 一次性更新已经交给 ArmTask；下一周期不重放应用来源的旧请求。 */
        g_input_task.arm_command.target_update_mask = 0U;
        g_input_task.arm_command.kp_update_mask = 0U;
        g_input_task.arm_command.kd_update_mask = 0U;
        g_input_task.arm_command.zero_request_mask = 0U;
        g_input_task.arm_command.gripper_request_update = false;
        g_input_task.arm_command.local_pose_start = false;
        g_input_task.arm_command.gripper_home_start = false;
        g_input_task.arm_command.application_request_update = false;
        BoardLinkSystem_Process(HAL_GetTick());
        /* Drop elapsed deadlines rather than replaying input cycles. */
        if (xTaskDelayUntil(&wake_time, pdMS_TO_TICKS(1U)) == pdFALSE)
        {
            wake_time = xTaskGetTickCount();
            (void)xTaskDelayUntil(&wake_time, pdMS_TO_TICKS(1U));
        }
    }
}
