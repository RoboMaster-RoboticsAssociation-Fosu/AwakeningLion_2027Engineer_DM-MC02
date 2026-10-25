/** @file test_arm_debug_configuration.c
 * @brief Real ArmTask and motor drivers with recorded CAN and generated replies.
 * @note Host only: never register this fixture in the firmware project.
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "arm_task.c"
#include "cmsis_os2.h"
/* BEGIN host-only CAN/RTOS boundary: replace peripheral transport and scheduler,
 * while keeping the production owner and vendor codecs. Remove with this test.
 */
FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
static uint32_t clock_ms;
static unsigned lock_depth, delay_calls, motion_count, disable_count, enable_count;
static bool inject_configuration_during_send;
static unsigned fail_id, suppress_id, mode_commands;
static uint16_t present_mask = 0xFFU, blocked_enable_mask, fail_enable_mask;
static unsigned axis_motion[ARM_JOINT_COUNT], axis_disable[ARM_JOINT_COUNT];
static ArmTask_t initial_arm;
static uint8_t last_motion[8][8];
static uint8_t wire_state[8];
static uint16_t position_code[8] = {33000,34000,35000,36000,37000,38000,39000,40000};
void vPortEnterCritical(void) { ++lock_depth; }
void vPortExitCritical(void) { assert(lock_depth > 0); --lock_depth; }
uint32_t DWT_GetTimeMs(void) { return clock_ms; }
TickType_t xTaskGetTickCount(void) { return clock_ms; }
BaseType_t xTaskDelayUntil(TickType_t *previous, TickType_t increment) { *previous += increment; return pdTRUE; }
osStatus_t osDelay(uint32_t ticks) { delay_calls += ticks; return osOK; }
bool LedSystem_SetFault(LedSystemFault_e fault, bool active) { (void)fault; (void)active; return true; }
/* Publish bytes through the actual vendor decoders, never directly populate owner feedback. */
static void reply(unsigned joint)
{
    FDCAN_RxHeaderTypeDef header = {0};
    uint8_t data[8] = {0};
    if (suppress_id == joint + 1U || (present_mask & (1U << joint)) == 0U) { return; }
    header.Identifier = joint < 6U ? 0x11U + joint : 0xFDU;
    header.IdType = FDCAN_STANDARD_ID; header.RxFrameType = FDCAN_DATA_FRAME;
    header.FDFormat = FDCAN_CLASSIC_CAN; header.BitRateSwitch = FDCAN_BRS_OFF;
    header.DataLength = FDCAN_DLC_BYTES_8;
    data[0] = (uint8_t)(joint + 1U);
    if (joint < 6U) { data[0] |= (uint8_t)(wire_state[joint] << 4); }
    data[1] = (uint8_t)(position_code[joint] >> 8); data[2] = (uint8_t)position_code[joint];
    data[3] = 0x80; data[4] = 0x08; data[5] = 0x00;
    data[6] = joint < 6U ? 25U : (uint8_t)(wire_state[joint] << 6); data[7] = 25;
    ArmTask_OnCanRx(joint < 3U ? &hfdcan1 : (joint < 6U ? &hfdcan2 : &hfdcan3), &header, data, 8U);
}
static HAL_StatusTypeDef transmit(FDCAN_HandleTypeDef *bus, uint32_t id, const uint8_t *data)
{
    unsigned joint = (unsigned)(id & 0xFFU) - 1U;
    unsigned i; bool prefix = true;
    assert(lock_depth == 0U && joint < 8U);
    assert(bus == (joint < 3U ? &hfdcan1 : (joint < 6U ? &hfdcan2 : &hfdcan3)));
    if (fail_id == joint + 1U) { fail_id = 0U; return HAL_ERROR; }
    if ((id >> 8) == 3U) {
        ++mode_commands;
        FDCAN_RxHeaderTypeDef header = {0}; uint8_t parameter[8] = {0x05, 0x70, 0, 0, 0, 0, 0, 0};
        header.Identifier = id; header.DataLength = FDCAN_DLC_BYTES_8;
        header.IdType = FDCAN_STANDARD_ID; header.RxFrameType = FDCAN_DATA_FRAME;
        header.FDFormat = FDCAN_CLASSIC_CAN; header.BitRateSwitch = FDCAN_BRS_OFF;
        ArmTask_OnCanRx(bus, &header, parameter, 8U); return HAL_OK;
    }
    for (i=0U;i<6U;++i) { if (data[i] != 0xFFU) { prefix=false; } }
    if (prefix && data[7] == 0xFDU) { ++disable_count; ++axis_disable[joint]; wire_state[joint]=0U; }
    else if (prefix && data[7] == 0xFCU) {
        if (data[6] == 0xFFU) {
            if ((fail_enable_mask & (1U << joint)) != 0U) { return HAL_ERROR; }
            ++enable_count;
            if ((blocked_enable_mask & (1U << joint)) == 0U) { wire_state[joint] = joint < 6U ? 1U : 2U; }
        }
        else { ++mode_commands; }
    } else {
        ++motion_count; ++axis_motion[joint]; memcpy(last_motion[joint],data,8);
        if (inject_configuration_during_send && joint == 0U) {
            inject_configuration_during_send = false;
            assert(ArmTask_SetDebugValue(ARM_JOINT_YAW, ARM_DEBUG_TARGET_RAD, 2.5f));
            assert(ArmTask_SetDebugValue(ARM_JOINT_YAW, ARM_DEBUG_KP, 80.0f));
            assert(ArmTask_SetDebugValue(ARM_JOINT_YAW, ARM_DEBUG_KD, 1.25f));
        }
    }
    reply(joint); return HAL_OK;
}
uint8_t canx_send_data(FDCAN_HandleTypeDef *bus,uint32_t id,uint8_t *data,uint32_t length)
{ assert(length==8U); return (uint8_t)(transmit(bus,id,data)==HAL_OK ? 0U : 1U); }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *bus,const FDCAN_TxHeaderTypeDef *header,const uint8_t *data)
{ assert(header->IdType==FDCAN_STANDARD_ID && header->DataLength==FDCAN_DLC_BYTES_8); return transmit(bus,header->Identifier,data); }
/* END host-only CAN/RTOS boundary. */

/** @brief Run the same owner ordering as ArmTask_Run without an infinite scheduler. */
static void step(bool enabled,bool freeze,uint32_t time)
{
    ArmTaskCommand_t input = {.enabled=enabled,.freeze_targets=freeze};
    unsigned joint;
    clock_ms=time;
    for (joint=0U; joint<ARM_JOINT_COUNT; ++joint) { reply(joint); }
    ArmTask_Notify(&input);
    clock_ms=time; arm_task_apply_debug_configuration(freeze); arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(lock_depth==0U && delay_calls==0U);
}

/** @brief Fresh fixture state; real production initialization and vendor codecs are retained. */
static void reset_fixture(uint16_t installed)
{
    unsigned joint;
    g_arm_task = initial_arm;
    memset(&g_arm_input,0,sizeof(g_arm_input));
    memset(&g_arm_debug,0,sizeof(g_arm_debug));
    memset(g_arm_joint,0,sizeof(g_arm_joint));
    memset(wire_state,0,sizeof(wire_state));
    memset(axis_motion,0,sizeof(axis_motion));
    memset(axis_disable,0,sizeof(axis_disable));
    g_arm_management_started=false;
    g_arm_previous_enabled=false;
    g_arm_management_time_ms=0U;
    clock_ms=0U; present_mask=installed; blocked_enable_mask=fail_enable_mask=0U;
    fail_id=suppress_id=motion_count=disable_count=enable_count=mode_commands=0U;
    inject_configuration_during_send=false;
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { position_code[joint]=(uint16_t)(33000U+joint*1000U); }
}

/** @brief Each installed motor starts after its own new running feedback, regardless of peers. */
static void activate(void)
{
    step(false,false,0U); step(true,false,1U); step(true,false,2U);
}

/** @brief Exercise each possible single installed motor and every possible failed axis. */
static void test_independent_axes(void)
{
    unsigned failed,joint,time;
    for(failed=0U;failed<ARM_JOINT_COUNT;++failed) {
        float previous;
        reset_fixture((uint16_t)(1U<<failed)); activate();
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
            assert(axis_motion[joint]==(joint==failed?1U:0U));
            assert(g_arm_task.motor_error[joint]==(joint==failed?ARM_TASK_ERROR_NONE:ARM_TASK_ERROR_MOTOR_LOST));
        }
        assert(ArmTask_SetDebugValue((ArmJoint_e)failed,ARM_DEBUG_TARGET_RAD,1.5f));
        step(true,false,3U); assert(g_arm_task.control.applied_target_rad[failed]==1.5f);

        reset_fixture(0xFFU); activate(); previous=g_arm_task.control.applied_target_rad[failed];
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
            assert(ArmTask_SetDebugValue((ArmJoint_e)joint,ARM_DEBUG_TARGET_RAD,1.0f));
        }
        fail_id=failed+1U; step(true,false,3U);
        assert(g_arm_task.motor_error[failed]==ARM_TASK_ERROR_SEND_FAILED);
        assert(g_arm_task.control.applied_target_rad[failed]==previous);
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
            assert(axis_motion[joint]==(joint==failed?1U:2U) && axis_disable[joint]==1U);
            if(joint!=failed) { assert(g_arm_task.control.applied_target_rad[joint]==1.0f); }
        }
        step(true,false,4U); assert(g_arm_task.motor_error[failed]==ARM_TASK_ERROR_NONE);
        g_arm_task.control.joint_target_rad[failed]=NAN; step(true,false,5U);
        assert(g_arm_task.motor_error[failed]==ARM_TASK_ERROR_COMMAND_INVALID);
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { assert(axis_motion[joint]==(joint==failed?2U:4U)); }
        g_arm_task.control.joint_target_rad[failed]=2.0f; step(true,false,6U);
        assert(g_arm_task.motor_error[failed]==ARM_TASK_ERROR_NONE);

        reset_fixture(0xFFU); blocked_enable_mask=(uint16_t)(1U<<failed); activate();
        for(time=3U;time<=60U;++time) { step(true,false,time); }
        assert(g_arm_task.motor_error[failed]==ARM_TASK_ERROR_ENABLE_TIMEOUT);
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { assert(axis_motion[joint]==(joint==failed?0U:59U)); }
        blocked_enable_mask=0U; step(true,false,61U); step(true,false,62U);
        assert(g_arm_task.motor_error[failed]==ARM_TASK_ERROR_NONE && axis_motion[failed]==1U);

        reset_fixture(0xFFU); fail_enable_mask=(uint16_t)(1U<<failed); activate();
        for(time=3U;time<=11U;++time) { step(true,false,time); }
        assert(g_arm_task.motor_error[failed]==ARM_TASK_ERROR_SEND_FAILED);
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { assert(axis_motion[joint]==(joint==failed?0U:10U)); }
        fail_enable_mask=0U;
        for(time=12U;time<=22U;++time) { step(true,false,time); }
        assert(g_arm_task.motor_error[failed]==ARM_TASK_ERROR_NONE && axis_motion[failed]==1U);

        reset_fixture(0xFFU); activate();
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
            assert(ArmTask_SetDebugValue((ArmJoint_e)joint,ARM_DEBUG_TARGET_RAD,1.0f));
        }
        present_mask&=(uint16_t)~(1U<<failed);
        for(time=3U;time<=54U;++time) { step(true,false,time); }
        assert(g_arm_task.motor_error[failed]==ARM_TASK_ERROR_MOTOR_LOST);
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
            assert(axis_disable[joint]==1U);
            if(joint!=failed) { assert(axis_motion[joint]==53U && g_arm_task.motor_error[joint]==ARM_TASK_ERROR_NONE); }
        }
        present_mask|=(uint16_t)(1U<<failed); position_code[failed]=45000U;
        for(time=55U;time<=63U;++time) { step(true,false,time); }
        assert(g_arm_task.motor_error[failed]==ARM_TASK_ERROR_NONE);
        assert(g_arm_task.control.applied_target_rad[failed]==g_arm_task.joint_feedback[failed].angle_rad);
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
            if(joint!=failed) { assert(g_arm_task.control.applied_target_rad[joint]==1.0f); }
        }
    }
    reset_fixture(0xFFU); activate(); wire_state[ARM_JOINT_PITCH1]=8U; step(true,false,3U);
    assert(g_arm_task.motor_error[ARM_JOINT_PITCH1]==ARM_TASK_ERROR_MOTOR_FAULT);
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { assert(axis_motion[joint]==(joint==ARM_JOINT_PITCH1?1U:2U)); }
    wire_state[ARM_JOINT_PITCH1]=0U;
    for(time=4U;time<=12U;++time) { step(true,false,time); }
    assert(g_arm_task.motor_error[ARM_JOINT_PITCH1]==ARM_TASK_ERROR_NONE);
}

/** @brief Preserve mailbox ownership, latest-wins, driver limits and explicit remote behavior. */
static void test_debug_configuration(void)
{
    unsigned joint;
    float captured;
    reset_fixture(0xFFU);
    assert(!ArmTask_SetDebugValue((ArmJoint_e)-1,ARM_DEBUG_KP,1.0f));
    assert(!ArmTask_SetDebugValue(ARM_JOINT_COUNT,ARM_DEBUG_KP,1.0f));
    assert(!ArmTask_SetDebugValue(ARM_JOINT_YAW,(ArmDebugParameter_e)-1,1.0f));
    assert(!ArmTask_SetDebugValue(ARM_JOINT_YAW,ARM_DEBUG_PARAMETER_COUNT,1.0f));
    assert(!ArmTask_SetDebugValue(ARM_JOINT_YAW,ARM_DEBUG_KP,NAN));
    assert(!ArmTask_SetDebugValue(ARM_JOINT_YAW,ARM_DEBUG_KD,INFINITY));
    activate(); captured=g_arm_task.control.joint_target_rad[0];
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
        assert(ArmTask_SetDebugValue((ArmJoint_e)joint,ARM_DEBUG_TARGET_RAD,(float)joint*0.25f));
        assert(ArmTask_SetDebugValue((ArmJoint_e)joint,ARM_DEBUG_KP,10.0f+(float)joint));
        assert(ArmTask_SetDebugValue((ArmJoint_e)joint,ARM_DEBUG_KD,0.5f));
    }
    assert(ArmTask_SetDebugValue(ARM_JOINT_YAW,ARM_DEBUG_TARGET_RAD,1.5f));
    assert(g_arm_task.control.joint_target_rad[0]==captured); step(true,false,3U);
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
        assert(g_arm_task.control.applied_target_rad[joint]==(joint==0U?1.5f:(float)joint*0.25f));
        assert(g_arm_task.control.mit_gain[joint].kp==10.0f+(float)joint && g_arm_task.control.mit_gain[joint].kd==0.5f);
    }
    inject_configuration_during_send=true; step(true,false,4U);
    assert(g_arm_task.control.applied_target_rad[0]==1.5f); step(true,false,5U);
    assert(g_arm_task.control.applied_target_rad[0]==2.5f && g_arm_task.control.mit_gain[0].kp==80.0f);
    assert(ArmTask_SetDebugValue(ARM_JOINT_YAW,ARM_DEBUG_TARGET_RAD,4.0f));
    assert(ArmTask_SetDebugValue(ARM_JOINT_YAW,ARM_DEBUG_KP,12.0f)); step(true,true,6U);
    assert(g_arm_task.control.applied_target_rad[0]==2.5f && g_arm_task.control.mit_gain[0].kp==12.0f);
    assert(!ArmTask_SetDebugValue(ARM_JOINT_YAW,ARM_DEBUG_TARGET_RAD,5.0f));
    g_arm_task.control.joint_target_rad[1]=99.0f; step(true,true,7U); step(true,false,8U);
    assert(g_arm_task.control.applied_target_rad[0]==2.5f && g_arm_task.control.applied_target_rad[1]==0.25f);
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
        assert(ArmTask_SetDebugValue((ArmJoint_e)joint,ARM_DEBUG_TARGET_RAD,(joint%2U)==0U?100.0f:-100.0f));
        assert(ArmTask_SetDebugValue((ArmJoint_e)joint,ARM_DEBUG_KP,800.0f));
        assert(ArmTask_SetDebugValue((ArmJoint_e)joint,ARM_DEBUG_KD,-1.0f));
    }
    step(true,false,9U);
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
        float limit=joint<ARM_DAMIAO_MOTOR_COUNT?12.5f:12.57f;
        assert(g_arm_task.control.applied_target_rad[joint]==((joint%2U)==0U?limit:-limit));
        assert(g_arm_task.control.mit_gain[joint].kp==500.0f && g_arm_task.control.mit_gain[joint].kd==0.0f);
    }
    step(false,false,10U);
    assert(ArmTask_SetDebugValue(ARM_JOINT_YAW,ARM_DEBUG_TARGET_RAD,8.0f));
    assert(ArmTask_SetDebugValue(ARM_JOINT_YAW,ARM_DEBUG_KP,40.0f)); step(false,false,11U);
    captured=g_arm_task.control.applied_target_rad[0];
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { assert(axis_disable[joint]==2U && axis_motion[joint]==8U); }
    assert(g_arm_task.control.joint_target_rad[0]==8.0f); step(true,false,12U);
    assert(g_arm_task.control.applied_target_rad[0]==captured);
    assert(g_arm_task.control.joint_target_rad[0]==g_arm_task.joint_feedback[0].angle_rad);
    step(true,true,13U);
    assert(g_arm_task.control.applied_target_rad[0]==g_arm_task.joint_feedback[0].angle_rad);
    assert(g_arm_task.control.mit_gain[0].kp==40.0f);
}

/** @brief Enable deadlines and periodic scheduling survive millisecond wraparound. */
static void test_tick_wrap(void)
{
    uint32_t elapsed;
    uint32_t start=UINT32_MAX-2U;
    reset_fixture(0x03U); blocked_enable_mask=0x01U;
    step(false,false,start-1U); step(true,false,start);
    for(elapsed=1U;elapsed<=53U;++elapsed) { step(true,false,start+elapsed); }
    assert(g_arm_task.motor_error[0]==ARM_TASK_ERROR_ENABLE_TIMEOUT);
    assert(g_arm_task.motor_error[1]==ARM_TASK_ERROR_NONE && axis_motion[1]==53U);
}

/** @brief Test the real owner with both vendor drivers and all fixed CAN mappings. */
int main(void)
{
    initial_arm=g_arm_task;
    test_independent_axes(); test_debug_configuration(); test_tick_wrap();
    puts("PASS independent axes: partial assembly, enable/send failure, loss/fault recovery, debug configuration, RC, limits, tick wrap");
    return 0;
}
