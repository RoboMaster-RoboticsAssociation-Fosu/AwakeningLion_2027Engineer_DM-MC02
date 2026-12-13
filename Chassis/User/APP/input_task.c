/**
 * @file input_task.c
 * @brief UART5 遥控输入、SW2阶段和自动动作请求；电机执行仍由Chassis持有。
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

/* 同一ACTION阶段可接下一套动作；先清进度，避免把旧DONE当作新结果。 */
static ChassisControlPhase_e input_start_action(ChassisActionId_e action)
{
    if ((g_input_task.pending_phase == CHASSIS_CONTROL_LOCKED) &&
        ((g_input_task.previous_sw2 == RC_SW_UP) ||
            (g_input_task.previous_sw2 == RC_SW_MID)))
    {
        g_input_task.pending_phase = input_manual_phase(g_input_task.previous_sw2);
    }
    taskENTER_CRITICAL();
    g_chassis.requested_action = action;
#if CHASSIS_GANTRY_CONTROL_ENABLED
    if (ChassisAction_IsGantry(action))
    {
        g_chassis.gantry_transition_status = CHASSIS_LEG_TRANSITION_IDLE;
    }
    else
#endif
    {
        g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_IDLE;
    }
#if CHASSIS_GANTRY_CONTROL_ENABLED
    if ((action == CHASSIS_ACTION_STARTUP) && !g_chassis.gantry_enabled)
    {
        g_chassis.gantry_transition_status = CHASSIS_LEG_TRANSITION_IDLE;
    }
#endif
    taskEXIT_CRITICAL();
    return CHASSIS_CONTROL_ACTION;
}
#endif

static ChassisControlPhase_e input_update_control_phase(bool ready, uint8_t sw2)
{
    ChassisControlPhase_e phase = g_input_task.control_phase;
    const uint8_t previous_sw2 = g_input_task.previous_sw2;
    bool down_to_mid = false;
    bool mid_to_up = false;
    bool up_to_mid = false;
    bool mid_to_down = false;
#if CHASSIS_LEG_CONTROL_ENABLED
    uint8_t sw1;
    ChassisControlPhase_e applied_phase;
    ChassisLegTransitionStatus_e status;
    bool motor_fault;

    /* 忙碌期间也消费边沿，普通波轮请求不排队；重连首帧只建立基准。 */
    if (!ready || (previous_sw2 == 0U))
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
    status = g_chassis.leg_transition_status;
    motor_fault = g_chassis.leg_fault;
#if CHASSIS_GANTRY_CONTROL_ENABLED
    if ((phase == CHASSIS_CONTROL_GANTRY_HOMING) ||
        ((phase == CHASSIS_CONTROL_ACTION) && ChassisAction_IsGantry(g_chassis.requested_action)))
    {
        status = g_chassis.gantry_transition_status;
    }
    else if ((phase == CHASSIS_CONTROL_ACTION) &&
        (g_chassis.requested_action == CHASSIS_ACTION_STARTUP))
    {
        const ChassisLegTransitionStatus_e gantry_status = g_chassis.gantry_transition_status;
        if ((status < CHASSIS_LEG_TRANSITION_DONE) || (gantry_status < CHASSIS_LEG_TRANSITION_DONE))
        {
            status = CHASSIS_LEG_TRANSITION_RUNNING;
        }
        else if (gantry_status == CHASSIS_LEG_TRANSITION_FAILED)
        {
            status = CHASSIS_LEG_TRANSITION_FAILED;
        }
    }
    /* 底盘组故障停止不抢占仍在执行的龙门架动作。 */
    if ((applied_phase == CHASSIS_CONTROL_STOP) &&
        (g_chassis.gantry_transition_status == CHASSIS_LEG_TRANSITION_RUNNING))
    {
        applied_phase = phase;
    }
#endif
    taskEXIT_CRITICAL();

    if (!ready || (sw2 != RC_SW_UP) ||
        (phase != CHASSIS_CONTROL_ACTIVE) || motor_fault)
    {
        g_chassis.leg_suspension_enabled = false;
    }
#endif

    if (ready)
    {
        down_to_mid = (previous_sw2 == RC_SW_DOWN) && (sw2 == RC_SW_MID);
        mid_to_up = (previous_sw2 == RC_SW_MID) && (sw2 == RC_SW_UP);
        up_to_mid = (previous_sw2 == RC_SW_UP) && (sw2 == RC_SW_MID);
        mid_to_down = (previous_sw2 == RC_SW_MID) && (sw2 == RC_SW_DOWN);
        g_input_task.previous_sw2 = sw2;
#if CHASSIS_LEG_CONTROL_ENABLED
        g_input_task.previous_sw1 = sw1;
#endif
    }
    else
    {
        g_input_task.previous_sw2 = 0U;
    }

#if CHASSIS_LEG_CONTROL_ENABLED
    /* STOP只用于明确下电/反馈故障；遥控离线使用LOCKED，不撤销龙门架持位。 */
    if ((phase == CHASSIS_CONTROL_STOP) || (applied_phase == CHASSIS_CONTROL_STOP))
    {
        g_input_task.pending_phase = CHASSIS_CONTROL_LOCKED;
        if (ready && (sw2 == RC_SW_DOWN))
        {
            g_input_task.gantry_selected = false;
        }
        return applied_phase == CHASSIS_CONTROL_STOP ?
            CHASSIS_CONTROL_LOCKED : CHASSIS_CONTROL_STOP;
    }
    if (((phase == CHASSIS_CONTROL_ACTION) && ready && (sw2 == RC_SW_DOWN)) ||
        ((phase == CHASSIS_CONTROL_MOVE_TO_GROUND) && ready &&
            (previous_sw2 != RC_SW_DOWN) && (previous_sw2 != 0U) &&
            (sw2 == RC_SW_DOWN)))
    {
        g_input_task.pending_phase = CHASSIS_CONTROL_LOCKED;
        g_input_task.gantry_selected = false;
        return CHASSIS_CONTROL_STOP;
    }

    /* 两种标定都执行完再接受新请求，不重复启动、不打断其他动作。 */
    if ((phase == CHASSIS_CONTROL_HOMING) ||
        (phase == CHASSIS_CONTROL_GANTRY_HOMING))
    {
        if ((applied_phase != phase) ||
            ((status != CHASSIS_LEG_TRANSITION_DONE) &&
                (status != CHASSIS_LEG_TRANSITION_FAILED)))
        {
            return phase;
        }
        phase = CHASSIS_CONTROL_LOCKED;
        g_input_task.pending_phase = CHASSIS_CONTROL_LOCKED;
    }

    if ((phase == CHASSIS_CONTROL_ACTION) ||
        (phase == CHASSIS_CONTROL_MOVE_TO_GROUND))
    {
        /* 正常切档只保留最新有效阶段，不把中途MID->UP当成另一次抬升。 */
        if (ready && (down_to_mid || mid_to_up || up_to_mid))
        {
            g_input_task.pending_phase = input_manual_phase(sw2);
        }
        if ((applied_phase != phase) ||
            ((status != CHASSIS_LEG_TRANSITION_DONE) &&
                (status != CHASSIS_LEG_TRANSITION_FAILED)))
        {
            return phase;
        }
#if CHASSIS_GANTRY_CONTROL_ENABLED
        if ((status == CHASSIS_LEG_TRANSITION_DONE) &&
            g_input_task.gantry_selected &&
            (g_input_task.previous_sw1 != RC_SW_DOWN))
        {
            g_input_task.gantry_selected = false;
            if (g_chassis.gantry_enabled && !g_chassis.gantry_fault &&
                (ChassisAction_Get(CHASSIS_ACTION_GANTRY_RETURN, NULL) != 0U))
            {
                /* 先回零位，原有SW2待处理请求留到返回动作结束。 */
                return input_start_action(CHASSIS_ACTION_GANTRY_RETURN);
            }
        }
#endif
        const bool ground_completed = (phase == CHASSIS_CONTROL_MOVE_TO_GROUND);
        phase = ready ? input_manual_phase(sw2) : CHASSIS_CONTROL_LOCKED;
        if (g_input_task.pending_phase != CHASSIS_CONTROL_LOCKED)
        {
            phase = g_input_task.pending_phase;
        }
        g_input_task.pending_phase = CHASSIS_CONTROL_LOCKED;
        if (ground_completed)
        {
            if (phase == CHASSIS_CONTROL_ACTIVE)
            {
                g_input_task.pending_phase = CHASSIS_CONTROL_ACTIVE;
                return input_start_action(CHASSIS_ACTION_STARTUP);
            }
            if (phase == CHASSIS_CONTROL_EXTENDED)
            {
                phase = CHASSIS_CONTROL_MID_READY;
            }
        }
        return phase;
    }

    /* 普通MID->DOWN下降；UP直接拨到DOWN则停止。 */
    if (ready && (sw2 == RC_SW_DOWN) &&
        ((phase == CHASSIS_CONTROL_ACTIVE) ||
            (phase == CHASSIS_CONTROL_EXTENDED) ||
            (phase == CHASSIS_CONTROL_MID_READY)
#if CHASSIS_GANTRY_CONTROL_ENABLED
            || g_chassis.gantry_enabled
#endif
        ))
    {
        g_input_task.gantry_selected = false;
        return mid_to_down ? CHASSIS_CONTROL_MOVE_TO_GROUND : CHASSIS_CONTROL_STOP;
    }

    ChassisControlPhase_e homing = g_input_task.pending_phase;
    if (ready && (sw2 == RC_SW_DOWN))
    {
        if ((g_input_task.edge.iw_edges & RC_IW_EDGE_ENTER_DOWN) != 0U)
        {
            homing = CHASSIS_CONTROL_HOMING;
        }
#if CHASSIS_GANTRY_CONTROL_ENABLED
        else if ((g_input_task.edge.iw_edges & RC_IW_EDGE_ENTER_UP) != 0U)
        {
            homing = CHASSIS_CONTROL_GANTRY_HOMING;
        }
#endif
    }
    if ((homing == CHASSIS_CONTROL_HOMING) ||
        (homing == CHASSIS_CONTROL_GANTRY_HOMING))
    {
        if (applied_phase == homing)
        {
            g_input_task.pending_phase = homing;
            return CHASSIS_CONTROL_LOCKED;
        }
        g_input_task.pending_phase = CHASSIS_CONTROL_LOCKED;
        g_input_task.gantry_selected = false;
        return homing;
    }
#endif

    if (!ready)
    {
#if CHASSIS_LEG_CONTROL_ENABLED
        if ((phase == CHASSIS_CONTROL_ACTIVE) || (phase == CHASSIS_CONTROL_EXTENDED) ||
            (phase == CHASSIS_CONTROL_MID_READY))
        {
            g_input_task.pending_phase = phase;
        }
#endif
        return CHASSIS_CONTROL_LOCKED;
    }

#if CHASSIS_LEG_CONTROL_ENABLED
    if ((previous_sw2 == 0U) && (phase == CHASSIS_CONTROL_LOCKED) &&
        ((g_input_task.pending_phase == CHASSIS_CONTROL_ACTIVE) ||
            (g_input_task.pending_phase == CHASSIS_CONTROL_EXTENDED) ||
            (g_input_task.pending_phase == CHASSIS_CONTROL_MID_READY)))
    {
        const ChassisControlPhase_e saved_phase = g_input_task.pending_phase;
        g_input_task.pending_phase = CHASSIS_CONTROL_LOCKED;
        if (saved_phase == CHASSIS_CONTROL_MID_READY)
        {
            return sw2 == RC_SW_DOWN ? CHASSIS_CONTROL_LOCKED : CHASSIS_CONTROL_MID_READY;
        }
        return sw2 == RC_SW_DOWN ? CHASSIS_CONTROL_STOP : input_manual_phase(sw2);
    }
#endif

#if CHASSIS_LEG_CONTROL_ENABLED && CHASSIS_GANTRY_CONTROL_ENABLED
    if (g_input_task.gantry_selected && (sw1 != RC_SW_DOWN))
    {
        g_input_task.gantry_selected = false;
        if (g_chassis.gantry_enabled && !g_chassis.gantry_fault &&
            (ChassisAction_Get(CHASSIS_ACTION_GANTRY_RETURN, NULL) != 0U))
        {
            return input_start_action(CHASSIS_ACTION_GANTRY_RETURN);
        }
    }
    if ((sw2 == RC_SW_UP) && (sw1 == RC_SW_DOWN) && !mid_to_up &&
        !g_chassis.leg_suspension_enabled &&
        g_chassis.gantry_enabled && !g_chassis.gantry_fault)
    {
        g_input_task.gantry_selected = true;
        const ChassisActionId_e action =
            (g_input_task.edge.iw_edges & RC_IW_EDGE_ENTER_UP) ?
                CHASSIS_ACTION_GANTRY_EXTEND : CHASSIS_ACTION_GANTRY_INSTALL;
        if (((g_input_task.edge.iw_edges &
                (RC_IW_EDGE_ENTER_UP | RC_IW_EDGE_ENTER_DOWN)) != 0U) &&
            (ChassisAction_Get(action, NULL) != 0U))
        {
            return input_start_action(action);
        }
    }
#endif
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
            return input_start_action(phase == CHASSIS_CONTROL_MID_READY ?
                CHASSIS_ACTION_STARTUP : CHASSIS_ACTION_INITIAL);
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
            (sw2 == RC_SW_UP) && !motor_fault)
        {
            if (g_chassis.leg_suspension_enabled && (sw1 != RC_SW_MID))
            {
                g_chassis.leg_suspension_enabled = false;
                return input_start_action(CHASSIS_ACTION_INITIAL);
            }
            if (sw1 == RC_SW_MID)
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
                return input_start_action(CHASSIS_ACTION_STEP_UP);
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

#if CHASSIS_LEG_CONTROL_ENABLED && CHASSIS_GANTRY_CONTROL_ENABLED
static void input_update_gantry_manual(bool ready, uint8_t sw2)
{
    float speed = 0.0F;
    if (ready && (sw2 == RC_SW_UP) &&
        ((g_input_task.control_phase == CHASSIS_CONTROL_ACTIVE) ||
            (g_input_task.control_phase == CHASSIS_CONTROL_LOCKED)))
    {
        taskENTER_CRITICAL();
        const int16_t channel = remote_ctrl.rc.ch[3];
        const uint8_t sw1 = remote_ctrl.rc.s[REMOTE_SWITCH_SW1];
        taskEXIT_CRITICAL();
        if ((sw1 == RC_SW_DOWN) &&
            ((channel > (int16_t)RC_CH_DEADZONE) || (channel < -(int16_t)RC_CH_DEADZONE)))
        {
            speed = (float)channel * STEPPER_MAX_SPEED_RAD_S / (float)RC_CH_VALUE_MAX;
        }
    }
    g_chassis.gantry_x_manual_speed_rad_s = speed;
}
#endif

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
        g_input_task.control_phase = input_update_control_phase(ready, sw2);
#if CHASSIS_LEG_CONTROL_ENABLED && CHASSIS_GANTRY_CONTROL_ENABLED
        input_update_gantry_manual(ready, sw2);
#endif
        ChassisTask_Notify(g_input_task.control_phase);
        (void)xTaskDelayUntil(&wake_time, pdMS_TO_TICKS(1U));
    }
}
