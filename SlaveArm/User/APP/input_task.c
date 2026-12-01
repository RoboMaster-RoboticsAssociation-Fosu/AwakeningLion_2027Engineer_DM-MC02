/**
 * @file input_task.c
 * @brief 遥控许可及所选输入来源 → 统一机械臂控制命令；USART10 始终由本任务调度。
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
#include "arm_usb_system.h"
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
        RcSystem_ReadSourceStatus(&g_input_task.remote_source);
        if (g_input_task.remote_source.source != RC_SOURCE_NONE &&
            g_input_task.remote_source.generation != g_input_task.source_generation)
        {
            g_input_task.source_generation = g_input_task.remote_source.generation;
            g_input_task.locked = true;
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
        ready = (RcSystem_IsReady() != 0U) && !remote_ctrl.rc_lost;
        sw2 = remote_ctrl.rc.s[REMOTE_SWITCH_SW2];
        sw1 = remote_ctrl.rc.s[REMOTE_SWITCH_SW1];
        ch1 = remote_ctrl.rc.ch[1];
        taskEXIT_CRITICAL();
        bool was_locked = g_input_task.locked;
        if (ready && RC_SWITCH_MOVED_TO_UP(sw2_edges))
        {
            g_input_task.locked = false;
        }
        if (RC_SWITCH_MOVED_TO_DOWN(sw2_edges) ||
            (ready && (sw2 == RC_SW_DOWN)))
        {
            /* 失能优先；重连首帧即使没有边沿，SW2 下位也必须保持失能。 */
            g_input_task.locked = true;
        }
        g_input_task.arm_command.enabled = !g_input_task.locked;
        g_input_task.arm_command.freeze_targets = !ready && !g_input_task.locked;
#if ARM_INPUT_SOURCE == ARM_INPUT_SOURCE_DEBUG_LINK
        DebugLinkSystem_TakeArmCommand(&g_input_task.arm_command);
#else
        ArmUsbSystem_TakeArmCommand(&g_input_task.arm_command, HAL_GetTick());
#endif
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
            /* 同一入口选择已有姿态，并分别触发一次夹爪 HOME。 */
            g_input_task.local_pose = ARM_LOCAL_POSE_INITIAL;
            g_input_task.arm_command.local_pose_start = true;
            g_input_task.arm_command.gripper_home_start = true;
            g_input_task.hand_guiding = false;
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
