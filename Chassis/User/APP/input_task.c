/**
 * @file input_task.c
 * @brief UART5 遥控输入及底盘阶段选择；USART10 板间通信暂时停用。
 */
#include "input_task.h"
#include "board_link_system.h"
#include "rc_system.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx_hal.h"

static InputTask_t g_input_task = {
    .control_phase = CHASSIS_CONTROL_LOCKED,
};

#if CHASSIS_LEG_CONTROL_ENABLED
/** @brief 将有效 SW2 档位映射为正常手动阶段。 */
static ChassisControlPhase_e input_manual_phase(uint8_t sw2)
{
    if (sw2 == RC_SW_UP)
    {
        return CHASSIS_CONTROL_ACTIVE;
    }
    if (sw2 == RC_SW_MID)
    {
        return CHASSIS_CONTROL_EXTENDED;
    }
    return CHASSIS_CONTROL_LOCKED;
}
#endif

/** @brief 自动流程完整结束后，再处理已接受的 SW2 请求。 */
static ChassisControlPhase_e input_update_control_phase(
    bool ready, uint8_t sw2)
{
    ChassisControlPhase_e phase = g_input_task.control_phase;
    bool down_to_mid = false;
    bool mid_to_up = false;
    bool up_to_mid = false;
    bool mid_to_down = false;
#if CHASSIS_LEG_CONTROL_ENABLED
    uint8_t sw1;
    ChassisControlPhase_e applied_phase;
    ChassisLegTransitionStatus_e transition_status;
    bool leg_fault;

    /* 每周期推进游标，忙碌期间的波轮请求也会被消费，不在动作结束后回放。 */
    if (!ready || (g_input_task.previous_sw2 == 0U))
    {
        Remote_EdgeCursor_Init(&g_input_task.edge);
    }
    else
    {
        Remote_EdgeCursor_Poll(&g_input_task.edge);
    }
    taskENTER_CRITICAL();
    sw1 = remote_ctrl.rc.s[REMOTE_SWITCH_SW1];
    applied_phase = g_chassis.applied_phase;
    transition_status = g_chassis.leg_transition_status;
    leg_fault = g_chassis.leg_fault;
    taskEXIT_CRITICAL();

    if (!ready || (sw2 != RC_SW_UP) ||
        (phase != CHASSIS_CONTROL_ACTIVE) || leg_fault)
    {
        g_chassis.leg_suspension_enabled = false;
    }
#endif

    /* 1. 识别有效档位边沿；重连时先建立新基准。 */
    if (ready)
    {
        down_to_mid =
            (g_input_task.previous_sw2 == RC_SW_DOWN) && (sw2 == RC_SW_MID);
        mid_to_up =
            (g_input_task.previous_sw2 == RC_SW_MID) && (sw2 == RC_SW_UP);
        up_to_mid =
            (g_input_task.previous_sw2 == RC_SW_UP) && (sw2 == RC_SW_MID);
        mid_to_down =
            (g_input_task.previous_sw2 == RC_SW_MID) && (sw2 == RC_SW_DOWN);
        g_input_task.previous_sw2 = sw2;
    }
    else
    {
        /* 重连只建立新的边沿基准；已接受的自动请求继续保留。 */
        g_input_task.previous_sw2 = 0U;
        if ((g_input_task.pending_phase != CHASSIS_CONTROL_HOMING) &&
            (g_input_task.pending_phase != CHASSIS_CONTROL_ACTION) &&
            (g_input_task.pending_phase != CHASSIS_CONTROL_MOVE_TO_GROUND))
        {
            g_input_task.pending_phase = CHASSIS_CONTROL_LOCKED;
        }
    }

#if CHASSIS_LEG_CONTROL_ENABLED
    /* 手动归零执行中丢弃所有新请求；结束后回到锁定。 */
    if (phase == CHASSIS_CONTROL_HOMING)
    {
        if ((applied_phase != phase) ||
            (transition_status == CHASSIS_LEG_TRANSITION_RUNNING))
        {
            return phase;
        }
        phase = CHASSIS_CONTROL_LOCKED;
        g_input_task.pending_phase = CHASSIS_CONTROL_LOCKED;
    }

    /* DOWN 档新上拨发起归零；请求接收及忙碌时丢弃均由 Input 负责。 */
    if ((g_input_task.pending_phase == CHASSIS_CONTROL_HOMING) ||
        (ready && (sw2 == RC_SW_DOWN) &&
            ((g_input_task.edge.iw_edges & RC_IW_EDGE_ENTER_UP) != 0U)))
    {
        /* 再次归零前先确认底盘退出旧阶段，避免把旧完成进度当作新结果。 */
        if (applied_phase == CHASSIS_CONTROL_HOMING)
        {
            g_input_task.pending_phase = CHASSIS_CONTROL_HOMING;
            return CHASSIS_CONTROL_LOCKED;
        }
        g_input_task.pending_phase = CHASSIS_CONTROL_LOCKED;
        return CHASSIS_CONTROL_HOMING;
    }

    /* 2. 其他自动流程先执行完毕，再处理等待中的档位请求。 */
    if ((phase == CHASSIS_CONTROL_ACTION) ||
        (phase == CHASSIS_CONTROL_MOVE_TO_GROUND))
    {
        if (ready &&
            (mid_to_down || mid_to_up || up_to_mid || down_to_mid))
        {
            if (mid_to_down)
            {
                g_input_task.pending_phase = CHASSIS_CONTROL_MOVE_TO_GROUND;
            }
            else if (mid_to_up)
            {
                g_input_task.pending_phase = CHASSIS_CONTROL_ACTION;
            }
            else
            {
                g_input_task.pending_phase =
                    (phase == CHASSIS_CONTROL_MOVE_TO_GROUND) ? CHASSIS_CONTROL_MID_READY : CHASSIS_CONTROL_EXTENDED;
            }
        }

        if ((applied_phase != phase) ||
            ((transition_status != CHASSIS_LEG_TRANSITION_DONE) &&
                (transition_status != CHASSIS_LEG_TRANSITION_FAILED)))
        {
            return phase;
        }

        if (transition_status == CHASSIS_LEG_TRANSITION_FAILED)
        {
            phase = ready ? CHASSIS_CONTROL_MID_READY : CHASSIS_CONTROL_LOCKED;
            if (ready && leg_fault)
            {
                phase = input_manual_phase(sw2);
            }
        }
        else
        {
            const ChassisControlPhase_e completed_phase = phase;

            phase = CHASSIS_CONTROL_LOCKED;
            if (ready &&
                (completed_phase == CHASSIS_CONTROL_ACTION))
            {
                phase = input_manual_phase(sw2);
            }

            /*
             * 有效遥控期间已经接受的抬腿/下降请求，
             * 不因随后掉线而丢失。
             */
            if ((g_input_task.pending_phase != CHASSIS_CONTROL_LOCKED) &&
                ((g_input_task.pending_phase != completed_phase) ||
                    ((g_input_task.pending_phase == CHASSIS_CONTROL_ACTION) &&
                        (g_chassis.requested_action != CHASSIS_ACTION_INITIAL))))
            {
                phase = g_input_task.pending_phase;
                if (phase == CHASSIS_CONTROL_ACTION)
                {
                    g_chassis.requested_action = CHASSIS_ACTION_INITIAL;
                    if (completed_phase == CHASSIS_CONTROL_ACTION)
                    {
                        /* 上台阶后再回初始位：先确认退出旧动作，避免误读旧 DONE。 */
                        return CHASSIS_CONTROL_MID_READY;
                    }
                }
            }
        }

        g_input_task.pending_phase = CHASSIS_CONTROL_LOCKED;
        return phase;
    }

    if ((phase == CHASSIS_CONTROL_MID_READY) &&
        (g_input_task.pending_phase == CHASSIS_CONTROL_ACTION))
    {
        if (applied_phase != phase)
        {
            return phase;
        }
        g_input_task.pending_phase = CHASSIS_CONTROL_LOCKED;
        return CHASSIS_CONTROL_ACTION;
    }
#endif

    /* 3. 普通遥控掉线返回锁定；上面的自动流程不受此分支打断。 */
    if (!ready)
    {
        g_input_task.pending_phase = CHASSIS_CONTROL_LOCKED;
        return CHASSIS_CONTROL_LOCKED;
    }

    /* 4. 空闲或手动阶段响应新的 SW2 边沿。 */
    switch (phase)
    {
    case CHASSIS_CONTROL_LOCKED:
        if (down_to_mid)
        {
            phase = CHASSIS_CONTROL_MID_READY;
        }
        break;

    case CHASSIS_CONTROL_MID_READY:
    case CHASSIS_CONTROL_EXTENDED:
        if (mid_to_up)
        {
#if CHASSIS_LEG_CONTROL_ENABLED
            g_chassis.requested_action = CHASSIS_ACTION_INITIAL;
            phase = CHASSIS_CONTROL_ACTION;
#else
            phase = CHASSIS_CONTROL_ACTIVE;
#endif
        }
        else if (mid_to_down)
        {
#if CHASSIS_LEG_CONTROL_ENABLED
            phase = CHASSIS_CONTROL_MOVE_TO_GROUND;
#else
            phase = CHASSIS_CONTROL_LOCKED;
#endif
        }
        break;

    case CHASSIS_CONTROL_ACTIVE:
        if (up_to_mid)
        {
            phase = CHASSIS_CONTROL_EXTENDED;
        }
#if CHASSIS_LEG_CONTROL_ENABLED
        else if ((applied_phase == CHASSIS_CONTROL_ACTIVE) &&
            (sw2 == RC_SW_UP) && !leg_fault)
        {
            if (g_chassis.leg_suspension_enabled && (sw1 != RC_SW_MID))
            {
                g_chassis.leg_suspension_enabled = false;
                g_chassis.requested_action = CHASSIS_ACTION_INITIAL;
                phase = CHASSIS_CONTROL_ACTION;
            }
            else if (sw1 == RC_SW_MID)
            {
                if ((g_input_task.edge.iw_edges & RC_IW_EDGE_ENTER_DOWN) != 0U)
                {
                    g_chassis.leg_suspension_enabled = false;
                }
                else if ((g_input_task.edge.iw_edges & RC_IW_EDGE_ENTER_UP) != 0U)
                {
                    g_chassis.leg_suspension_enabled = true;
                }
            }
            else if ((sw1 == RC_SW_UP) &&
                ((g_input_task.edge.iw_edges & RC_IW_EDGE_ENTER_UP) != 0U) &&
                (ChassisAction_Get(CHASSIS_ACTION_STEP_UP, NULL) != 0U))
            {
                g_chassis.leg_suspension_enabled = false;
                g_chassis.requested_action = CHASSIS_ACTION_STEP_UP;
                phase = CHASSIS_CONTROL_ACTION;
            }
        }
#endif
        break;

    default:
        phase = CHASSIS_CONTROL_LOCKED;
        break;
    }
    return phase;
}

void InputTask_Run(void)
{
    TickType_t wake_time = xTaskGetTickCount();

    for (;;)
    {
        uint8_t sw2;
        bool ready;

        RcSystem_Process();
        /* BoardLinkSystem_Process(HAL_GetTick()); */
        taskENTER_CRITICAL();
        ready = (RcSystem_IsReady() != 0U) && !remote_ctrl.rc_lost;
        sw2 = remote_ctrl.rc.s[REMOTE_SWITCH_SW2];
        taskEXIT_CRITICAL();

        g_input_task.control_phase =
            input_update_control_phase(ready, sw2);
        ChassisTask_Notify(g_input_task.control_phase);
        (void)xTaskDelayUntil(&wake_time, pdMS_TO_TICKS(1U));
    }
}
