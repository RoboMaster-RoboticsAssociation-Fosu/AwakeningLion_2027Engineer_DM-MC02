#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "input_task.h"

ChassisTask_t g_chassis;
Remote_Info_t remote_ctrl;
static uint32_t pending_edges;
static uint32_t poll_count;

void vPortEnterCritical(void) {}
void vPortExitCritical(void) {}
/* The task loop is linked but must never run in this phase-selection test. */
TickType_t xTaskGetTickCount(void) { abort(); }
BaseType_t xTaskDelayUntil(TickType_t *wake, TickType_t period)
{
    (void)wake;
    (void)period;
    abort();
}
void RcSystem_Process(void) { abort(); }
uint8_t RcSystem_IsReady(void) { abort(); }
void ChassisTask_Notify(ChassisControlPhase_e phase)
{
    (void)phase;
    abort();
}
void Remote_EdgeCursor_Init(RC_EdgeCursor_t *cursor)
{
    memset(cursor, 0, sizeof(*cursor));
    pending_edges = 0U;
}
void Remote_EdgeCursor_Poll(RC_EdgeCursor_t *cursor)
{
    cursor->iw_edges = pending_edges;
    pending_edges = 0U;
    ++poll_count;
}
uint32_t ChassisAction_Get(ChassisActionId_e action, const ChassisActionCommand_t **commands)
{
    (void)commands;
    return action == CHASSIS_ACTION_STEP_UP ? 1U : 0U;
}
#include "../User/APP/input_task.c"

#define CHECK(condition) do { \
    if (!(condition)) { \
        printf("FAIL line %d: %s\n", __LINE__, #condition); \
        return 1; \
    } \
} while (0)

static ChassisControlPhase_e step(uint8_t sw2, uint8_t sw1, uint32_t edges, bool ready)
{
    remote_ctrl.rc.s[REMOTE_SWITCH_SW1] = sw1;
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = sw2;
    remote_ctrl.rc_lost = !ready;
    pending_edges = edges;
    g_input_task.control_phase = input_update_control_phase(ready, sw2);
    return g_input_task.control_phase;
}
static void reset(ChassisControlPhase_e phase, uint8_t previous_sw2)
{
    g_input_task = (InputTask_t){.control_phase = phase, .previous_sw2 = previous_sw2};
    g_chassis = (ChassisTask_t){.applied_phase = phase,
        .leg_transition_status = CHASSIS_LEG_TRANSITION_DONE};
}
int main(void)
{
    reset(CHASSIS_CONTROL_LOCKED, 0U);
    CHECK(step(RC_SW_DOWN, RC_SW_MID, 0U, true) == CHASSIS_CONTROL_LOCKED);
    CHECK(step(RC_SW_MID, RC_SW_MID, 0U, true) == CHASSIS_CONTROL_MID_READY);
    CHECK(step(RC_SW_UP, RC_SW_MID, 0U, true) == CHASSIS_CONTROL_ACTION);
    CHECK(g_chassis.requested_action == CHASSIS_ACTION_STARTUP);
    g_chassis.applied_phase = CHASSIS_CONTROL_ACTION;
    g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_RUNNING;
    const uint32_t polls = poll_count;
    CHECK(step(RC_SW_UP, RC_SW_UP, RC_IW_EDGE_ENTER_UP, true) == CHASSIS_CONTROL_ACTION);
    CHECK(poll_count == polls + 1U && pending_edges == 0U);
    CHECK(g_chassis.requested_action == CHASSIS_ACTION_STARTUP);
    g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_DONE;
    CHECK(step(RC_SW_UP, RC_SW_UP, 0U, true) == CHASSIS_CONTROL_ACTIVE);
    g_chassis.applied_phase = CHASSIS_CONTROL_ACTIVE;
    CHECK(step(RC_SW_UP, RC_SW_UP, RC_IW_EDGE_ENTER_UP, true) == CHASSIS_CONTROL_ACTION);
    CHECK(g_chassis.requested_action == CHASSIS_ACTION_STEP_UP);
    g_chassis.applied_phase = CHASSIS_CONTROL_ACTION;
    g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_RUNNING;
    CHECK(step(RC_SW_DOWN, RC_SW_UP, 0U, true) == CHASSIS_CONTROL_STOP);
    reset(CHASSIS_CONTROL_EXTENDED, RC_SW_MID);
    CHECK(step(RC_SW_DOWN, RC_SW_MID, 0U, true) == CHASSIS_CONTROL_MOVE_TO_GROUND);
    reset(CHASSIS_CONTROL_LOCKED, RC_SW_DOWN);
    CHECK(step(RC_SW_DOWN, RC_SW_MID, RC_IW_EDGE_ENTER_UP, true) == CHASSIS_CONTROL_LOCKED);
    CHECK(step(RC_SW_DOWN, RC_SW_MID, RC_IW_EDGE_ENTER_DOWN, true) == CHASSIS_CONTROL_HOMING);
    g_chassis.applied_phase = CHASSIS_CONTROL_HOMING;
    g_chassis.leg_transition_status = CHASSIS_LEG_TRANSITION_RUNNING;
    CHECK(step(RC_SW_DOWN, RC_SW_MID, RC_IW_EDGE_ENTER_DOWN, true) == CHASSIS_CONTROL_HOMING);
    reset(CHASSIS_CONTROL_ACTIVE, RC_SW_UP);
    CHECK(step(RC_SW_UP, RC_SW_MID, RC_IW_EDGE_ENTER_UP, true) == CHASSIS_CONTROL_ACTIVE);
    CHECK(g_chassis.leg_suspension_enabled);
    CHECK(step(RC_SW_UP, RC_SW_MID, RC_IW_EDGE_ENTER_DOWN, true) == CHASSIS_CONTROL_ACTIVE);
    CHECK(!g_chassis.leg_suspension_enabled);
    CHECK(step(RC_SW_UP, RC_SW_MID, 0U, false) == CHASSIS_CONTROL_LOCKED);
    CHECK(step(RC_SW_UP, RC_SW_MID, RC_IW_EDGE_ENTER_UP, true) == CHASSIS_CONTROL_ACTIVE);
    CHECK(!g_chassis.leg_suspension_enabled);
    puts("PASS input phases: startup, busy edge consumption, stair request, DOWN protection, ground, homing direction/repeat, suspension and reconnect");
    return 0;
}
