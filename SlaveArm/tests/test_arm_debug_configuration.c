/** @file test_arm_debug_configuration.c
 * @brief Real ArmTask and motor drivers with recorded CAN and generated replies.
 * @note Host only: never register this fixture in the firmware project.
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <setjmp.h>
#include "arm_task.c"
#include "cmsis_os2.h"
/* Host-only memory barrier: production uses the Cortex-M intrinsic. */
#undef __DMB
#define __DMB() ((void)0)
#include "debug_link_system.c"
#include "input_task.c"
#include "usb_task.h"
/* BEGIN host-only ISR critical-section replacement; production keeps Cortex-M BASEPRI. */
#undef taskENTER_CRITICAL_FROM_ISR
#undef taskEXIT_CRITICAL_FROM_ISR
#define taskENTER_CRITICAL_FROM_ISR() (vPortEnterCritical(),0U)
#define taskEXIT_CRITICAL_FROM_ISR(saved) do { (void)(saved); vPortExitCritical(); } while (0)
#include "usb_task_scheduler_fixture.h"
#include "usb_task.c"
/* END host-only ISR critical-section replacement. */

/** @brief Exercise the production name mapper; permission/forwarding remains in the real input path. */
static bool submit_parameter(ArmJoint_e joint, DebugLinkArmParameter_e parameter, float value)
{
    static const char *const names[] = {"yaw", "pitch1", "roll1", "pitch2", "roll2", "pitch3", "roll3", "grip"};
    static const char *const suffixes[] = {"target_rad", "kp", "kd"};
    DebugLinkCommand_t command = {{0}, value};
    (void)snprintf(command.name, sizeof(command.name), "arm.%s.%s",
        (uint32_t)joint < ARM_JOINT_COUNT ? names[joint] : "invalid",
        (uint32_t)parameter < DEBUG_LINK_ARM_PARAMETER_COUNT ? suffixes[parameter] : "invalid");
    return debug_link_apply_command(&command);
}

/** @brief Build an explicit zero request through the same production name mapping. */
static bool submit_zero(ArmJoint_e joint)
{
    static const char *const names[] = {"yaw", "pitch1", "roll1", "pitch2", "roll2", "pitch3", "roll3", "grip"};
    DebugLinkCommand_t command = {{0}, 1.0f};
    (void)snprintf(command.name, sizeof(command.name), "arm.%s.set_zero",
        (uint32_t)joint < ARM_JOINT_COUNT ? names[joint] : "invalid");
    return debug_link_apply_command(&command);
}
/* BEGIN host-only CAN/RTOS boundary: replace peripheral transport and scheduler,
 * while keeping the production owner and vendor codecs. Remove with this test.
 */
FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
UART_HandleTypeDef huart7;
/* This integration fixture exercises input handoff, never peripheral UART IO. */
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart)
{ (void)uart; assert(false); return HAL_ERROR; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t length)
{ (void)uart; (void)data; (void)length; assert(false); return HAL_ERROR; }
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, const uint8_t *data, uint16_t length)
{ (void)uart; (void)data; (void)length; assert(false); return HAL_ERROR; }
static uint32_t clock_ms;
static uint32_t hal_offset_ms;
Remote_Info_t remote_ctrl;
static bool input_ready = true, input_cycle_active;
static RcSystemSourceStatus_t input_source;
static uint32_t input_edges, input_iw_edges, input_process_count, board_process_count;
static jmp_buf input_cycle_exit;
/* RC frame publication and one scheduler iteration are the only input boundaries replaced. */
void RcSystem_Process(void) { ++input_process_count; }
uint8_t RcSystem_IsReady(void) { return input_ready ? 1U : 0U; }
void Remote_EdgeCursor_Init(RC_EdgeCursor_t *cursor) { memset(cursor, 0, sizeof(*cursor)); }
void Remote_EdgeCursor_Poll(RC_EdgeCursor_t *cursor)
{
    cursor->switch_edges[REMOTE_SWITCH_SW2] = input_edges;
    cursor->iw_edges = input_iw_edges;
}
uint32_t HAL_GetTick(void) { return clock_ms + hal_offset_ms; }
bool USB_TransmitPersistent(const uint8_t *data, uint16_t length)
{ (void)data; (void)length; return false; }
void BoardLinkSystem_Process(uint32_t now_ms) { assert(now_ms == clock_ms); ++board_process_count; }
static unsigned lock_depth, delay_calls, motion_count, disable_count, enable_count;
static bool inject_configuration_during_send;
static unsigned fail_id, suppress_id, mode_commands;
static uint16_t present_mask = 0xFFU, blocked_enable_mask, fail_enable_mask;
static unsigned zero_count[ARM_JOINT_COUNT], fail_zero_id;
static unsigned axis_motion[ARM_JOINT_COUNT], axis_disable[ARM_JOINT_COUNT];
static ArmTask_t initial_arm;
static uint8_t last_motion[8][8];
static uint8_t wire_state[8];
static uint16_t position_code[8] = {33000,34000,35000,36000,37000,38000,39000,40000};
static uint16_t pitch2_velocity_code;
static uint16_t roll3_velocity_code;
void vPortEnterCritical(void) { ++lock_depth; }
void vPortExitCritical(void) { assert(lock_depth > 0); --lock_depth; }
uint32_t DWT_GetTimeMs(void) { return clock_ms; }
TickType_t xTaskGetTickCount(void) { return clock_ms; }
BaseType_t xTaskDelayUntil(TickType_t *previous, TickType_t increment)
{
    *previous += increment;
    if (input_cycle_active) { longjmp(input_cycle_exit, 1); }
    return pdTRUE;
}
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
    if (joint == ARM_JOINT_PITCH2 || joint == ARM_JOINT_ROLL3)
    {
        uint16_t velocity = joint == ARM_JOINT_PITCH2 ? pitch2_velocity_code : roll3_velocity_code;
        data[3] = (uint8_t)(velocity >> 4);
        data[4] = (uint8_t)((velocity << 4) | 0x08);
    }
    data[6] = joint < 6U ? 25U : (uint8_t)(wire_state[joint] << 6); data[7] = 25;
    ArmTask_OnCanRx(joint < 2U ? &hfdcan1 : &hfdcan2, &header, data, 8U);
}
static HAL_StatusTypeDef transmit(FDCAN_HandleTypeDef *bus, uint32_t id, const uint8_t *data)
{
    unsigned joint = (unsigned)(id & 0xFFU) - 1U;
    unsigned i; bool prefix = true;
    assert(lock_depth == 0U && joint < 8U);
    assert(bus == (joint < 2U ? &hfdcan1 : &hfdcan2));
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
    } else if (prefix && data[6] == 0xFFU && data[7] == 0xFEU) {
        ++zero_count[joint];
        if (fail_zero_id == joint + 1U) { fail_zero_id = 0U; return HAL_ERROR; }
        position_code[joint] = 32768U;
    } else {
        ++motion_count; ++axis_motion[joint]; memcpy(last_motion[joint],data,8);
        if (inject_configuration_during_send && joint == 0U) {
            inject_configuration_during_send = false;
            assert(submit_parameter(ARM_JOINT_YAW, DEBUG_LINK_ARM_TARGET_RAD, 2.5f));
            assert(submit_parameter(ARM_JOINT_YAW, DEBUG_LINK_ARM_KP, 80.0f));
            assert(submit_parameter(ARM_JOINT_YAW, DEBUG_LINK_ARM_KD, 1.25f));
        }
    }
    reply(joint); return HAL_OK;
}
uint8_t canx_send_data(FDCAN_HandleTypeDef *bus,uint32_t id,uint8_t *data,uint32_t length)
{ assert(length==8U); return (uint8_t)(transmit(bus,id,data)==HAL_OK ? 0U : 1U); }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *bus,const FDCAN_TxHeaderTypeDef *header,const uint8_t *data)
{ assert(header->IdType==FDCAN_STANDARD_ID && header->DataLength==FDCAN_DLC_BYTES_8); return transmit(bus,header->Identifier,data); }
/* Scheduling and remote-source publication remain outside this motor integration fixture. */
void RcSystem_ClearWebRemote(void) { }
bool RcSystem_OnWebRemote(const uint8_t frame[SBUS_RX_BUF_LEN], uint32_t controller, uint32_t sequence, bool active)
{ (void)frame; (void)controller; (void)sequence; (void)active; assert(false); return false; }
void RcSystem_ReadSourceStatus(RcSystemSourceStatus_t *status)
{ *status = input_source; }
/* END host-only CAN/RTOS boundary. */

/** @brief Run the same owner ordering as ArmTask_Run without an infinite scheduler. */
static void step(bool enabled,bool freeze,uint32_t time)
{
    ArmTaskCommand_t input = {.enabled=enabled,.freeze_targets=freeze};
    unsigned joint;
    clock_ms=time;
    for (joint=0U; joint<ARM_JOINT_COUNT; ++joint) { reply(joint); }
#if ARM_INPUT_SOURCE == ARM_INPUT_SOURCE_DEBUG_LINK
    DebugLinkSystem_TakeArmCommand(&input);
#endif
    ArmTask_Notify(&input);
    arm_task_read_command(&input);
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(lock_depth==0U && delay_calls==0U);
}

/** @brief Fresh fixture state; real production initialization and vendor codecs are retained. */
static void reset_fixture(uint16_t installed)
{
    unsigned joint;
    g_arm_task = initial_arm;
    memset(&host,0,sizeof(host));
    memset(&g_arm_position_pid,0,sizeof(g_arm_position_pid));
    hal_offset_ms=0U;
    /* Fixed 1ms fixture cadence; dedicated timing tests override individual axes explicitly. */
    for (joint=0U; joint<ARM_JOINT_COUNT; ++joint) {
        g_arm_task.control.period_ms[joint]=1U;
        g_arm_task.control.motion_limit[joint].speed_rad_s=0.5f;
        g_arm_task.control.motion_limit[joint].acceleration_rad_s2=1.0f;
    }
    memset(&g_arm_usb,0,sizeof(g_arm_usb));
    memset(&g_arm_application,0,sizeof(g_arm_application));
    memset(&g_arm_hand_guiding,0,sizeof(g_arm_hand_guiding));
    memset(&g_arm_manual, 0, sizeof(g_arm_manual));
    memset(&g_arm_local_pose,0,sizeof(g_arm_local_pose));
    g_arm_local_gripper_home = false;
    memset(&g_arm_torque, 0, sizeof(g_arm_torque));
    g_arm_remote_gripper = false;
    g_arm_pair_rebase_pending=false;
    g_arm_gripper_feedback_hold = false;
    g_arm_grip_follow_roll_feedback = false;
    g_arm_applied_grip_coordinate_rad = NAN;
    memset(&g_arm_input,0,sizeof(g_arm_input));
    memset(&g_debug_link_io,0,sizeof(g_debug_link_io));
    memset(&g_input_task,0,sizeof(g_input_task)); g_input_task.locked=true;
    memset(&remote_ctrl,0,sizeof(remote_ctrl));
    input_source = (RcSystemSourceStatus_t){.source = RC_SOURCE_PHYSICAL};
    input_ready=true; input_cycle_active=false; input_edges=input_iw_edges=input_process_count=board_process_count=0U;
    pitch2_velocity_code = 0x800U;
    roll3_velocity_code = 0x800U;
    memset(g_arm_motion_schedule,0,sizeof(g_arm_motion_schedule));
    memset(wire_state,0,sizeof(wire_state));
    memset(axis_motion,0,sizeof(axis_motion));
    memset(axis_disable,0,sizeof(axis_disable));
    memset(zero_count,0,sizeof(zero_count));
    fail_zero_id=0U;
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
            assert(joint == failed ? g_arm_task.motor_error[joint] == FAULT_NONE :
                   FaultCode_Check(g_arm_task.motor_error[joint]) == FAULT_CHECK_FEEDBACK);
        }
        assert(submit_parameter((ArmJoint_e)failed,DEBUG_LINK_ARM_TARGET_RAD,1.5f));
        step(true,false,3U); assert(g_arm_task.control.applied_target_rad[failed]==1.5f);

        reset_fixture(0xFFU); activate(); previous=g_arm_task.control.applied_target_rad[failed];
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
            assert(submit_parameter((ArmJoint_e)joint,DEBUG_LINK_ARM_TARGET_RAD,1.0f));
        }
        fail_id=failed+1U; step(true,false,3U);
        assert(FaultCode_Check(g_arm_task.motor_error[failed]) == FAULT_CHECK_QUEUE);
        assert(g_arm_task.control.applied_target_rad[failed]==previous);
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
            assert(axis_motion[joint]==(joint==failed?1U:2U) && axis_disable[joint]==1U);
            if(joint!=failed) { assert(g_arm_task.control.applied_target_rad[joint]==1.0f); }
        }
        step(true,false,4U); assert(g_arm_task.motor_error[failed]==FAULT_NONE);
        g_arm_task.control.joint_target_rad[failed]=NAN; step(true,false,5U);
        assert(FaultCode_Check(g_arm_task.motor_error[failed]) == FAULT_CHECK_CONTROL);
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { assert(axis_motion[joint]==(joint==failed?2U:4U)); }
        g_arm_task.control.joint_target_rad[failed]=2.0f; step(true,false,6U);
        assert(g_arm_task.motor_error[failed]==FAULT_NONE);

        reset_fixture(0xFFU); blocked_enable_mask=(uint16_t)(1U<<failed); activate();
        for(time=3U;time<=60U;++time) { step(true,false,time); }
        assert(FaultCode_Check(g_arm_task.motor_error[failed]) == FAULT_CHECK_ENABLE);
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { assert(axis_motion[joint]==(joint==failed?0U:59U)); }
        blocked_enable_mask=0U; step(true,false,61U); step(true,false,62U);
        assert(g_arm_task.motor_error[failed]==FAULT_NONE && axis_motion[failed]==1U);

        reset_fixture(0xFFU); fail_enable_mask=(uint16_t)(1U<<failed); activate();
        for(time=3U;time<=11U;++time) { step(true,false,time); }
        assert(FaultCode_Check(g_arm_task.motor_error[failed]) == FAULT_CHECK_QUEUE);
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { assert(axis_motion[joint]==(joint==failed?0U:10U)); }
        fail_enable_mask=0U;
        for(time=12U;time<=22U;++time) { step(true,false,time); }
        assert(g_arm_task.motor_error[failed]==FAULT_NONE && axis_motion[failed]==1U);

        reset_fixture(0xFFU); activate();
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
            assert(submit_parameter((ArmJoint_e)joint,DEBUG_LINK_ARM_TARGET_RAD,1.0f));
        }
        present_mask&=(uint16_t)~(1U<<failed);
        for(time=3U;time<=54U;++time) { step(true,false,time); }
        assert(FaultCode_Check(g_arm_task.motor_error[failed]) == FAULT_CHECK_FEEDBACK);
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
            assert(axis_disable[joint]==1U);
            if(joint!=failed) { assert(axis_motion[joint]==53U && g_arm_task.motor_error[joint]==FAULT_NONE); }
        }
        present_mask|=(uint16_t)(1U<<failed); position_code[failed]=45000U;
        for(time=55U;time<=63U;++time) { step(true,false,time); }
        assert(g_arm_task.motor_error[failed]==FAULT_NONE);
        assert(g_arm_task.control.applied_target_rad[failed]==g_arm_task.joint_feedback[failed].angle_rad);
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
            if(joint!=failed) { assert(g_arm_task.control.applied_target_rad[joint]==1.0f); }
        }
    }
    reset_fixture(0xFFU); activate(); wire_state[ARM_JOINT_PITCH1]=8U; step(true,false,3U);
    assert(FaultCode_Check(g_arm_task.motor_error[ARM_JOINT_PITCH1]) == FAULT_CHECK_DRIVE_STATE);
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { assert(axis_motion[joint]==(joint==ARM_JOINT_PITCH1?1U:2U)); }
    wire_state[ARM_JOINT_PITCH1]=0U;
    for(time=4U;time<=12U;++time) { step(true,false,time); }
    assert(g_arm_task.motor_error[ARM_JOINT_PITCH1]==FAULT_NONE);
}

/** @brief Preserve mailbox ownership, latest-wins, driver limits and explicit remote behavior. */
static void test_debug_configuration(void)
{
    unsigned joint;
    float captured;
    reset_fixture(0xFFU);
    assert(!submit_parameter((ArmJoint_e)-1,DEBUG_LINK_ARM_KP,1.0f));
    assert(!submit_parameter(ARM_JOINT_COUNT,DEBUG_LINK_ARM_KP,1.0f));
    assert(!submit_parameter(ARM_JOINT_YAW,(DebugLinkArmParameter_e)-1,1.0f));
    assert(!submit_parameter(ARM_JOINT_YAW,DEBUG_LINK_ARM_PARAMETER_COUNT,1.0f));
    assert(!submit_parameter(ARM_JOINT_YAW,DEBUG_LINK_ARM_KP,NAN));
    assert(!submit_parameter(ARM_JOINT_YAW,DEBUG_LINK_ARM_KD,INFINITY));
    activate(); captured=g_arm_task.control.joint_target_rad[0];
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
        assert(submit_parameter((ArmJoint_e)joint,DEBUG_LINK_ARM_TARGET_RAD,(float)joint*0.25f));
        assert(submit_parameter((ArmJoint_e)joint,DEBUG_LINK_ARM_KP,10.0f+(float)joint));
        assert(submit_parameter((ArmJoint_e)joint,DEBUG_LINK_ARM_KD,0.5f));
    }
    assert(submit_parameter(ARM_JOINT_YAW,DEBUG_LINK_ARM_TARGET_RAD,1.5f));
    assert(g_arm_task.control.joint_target_rad[0]==captured); step(true,false,3U);
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
        assert(g_arm_task.control.applied_target_rad[joint]==(joint==0U?1.5f:(float)joint*0.25f));
        assert(g_arm_task.control.joint_pid[joint].kp==10.0f+(float)joint && g_arm_task.control.joint_pid[joint].kd==0.5f);
    }
    inject_configuration_during_send=true; step(true,false,4U);
    assert(g_arm_task.control.applied_target_rad[0]==1.5f); step(true,false,5U);
    assert(g_arm_task.control.applied_target_rad[0]==2.5f && g_arm_task.control.joint_pid[0].kp==80.0f);
    assert(submit_parameter(ARM_JOINT_YAW,DEBUG_LINK_ARM_TARGET_RAD,4.0f));
    assert(submit_parameter(ARM_JOINT_YAW,DEBUG_LINK_ARM_KP,12.0f)); step(true,true,6U);
    assert(g_arm_task.control.applied_target_rad[0]==2.5f && g_arm_task.control.joint_pid[0].kp==12.0f);
    assert(!submit_parameter(ARM_JOINT_YAW,DEBUG_LINK_ARM_TARGET_RAD,5.0f));
    g_arm_task.control.joint_target_rad[1]=99.0f; step(true,true,7U); step(true,false,8U);
    assert(g_arm_task.control.applied_target_rad[0]==2.5f && g_arm_task.control.applied_target_rad[1]==0.25f);
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
        assert(submit_parameter((ArmJoint_e)joint,DEBUG_LINK_ARM_TARGET_RAD,(joint%2U)==0U?100.0f:-100.0f));
        assert(submit_parameter((ArmJoint_e)joint,DEBUG_LINK_ARM_KP,800.0f));
        assert(submit_parameter((ArmJoint_e)joint,DEBUG_LINK_ARM_KD,-1.0f));
    }
    step(true,false,9U);
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) {
        const ArmTransmission_t *transmission = &g_arm_transmission[joint];
        /* Installed axes clamp in joint coordinates before the drive encoding. */
        float requested = (joint % 2U) == 0U ? 100.0f : -100.0f;
        float measured = g_arm_task.joint_feedback[joint].angle_rad;
        float low = fminf(measured, transmission->control_min_rad);
        float high = fmaxf(measured, transmission->control_max_rad);
        float expected = fminf(fmaxf(requested, low), high);
        assert(fabsf(g_arm_task.control.applied_target_rad[joint] - expected) < 0.0001f);
        assert(g_arm_task.control.joint_pid[joint].kp==500.0f && g_arm_task.control.joint_pid[joint].kd==0.0f);
    }
    step(false,false,10U);
    assert(submit_parameter(ARM_JOINT_YAW,DEBUG_LINK_ARM_TARGET_RAD,8.0f));
    assert(submit_parameter(ARM_JOINT_YAW,DEBUG_LINK_ARM_KP,40.0f)); step(false,false,11U);
    captured=g_arm_task.control.applied_target_rad[0];
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { assert(axis_disable[joint]==2U && axis_motion[joint]==8U); }
    assert(g_arm_task.control.joint_target_rad[0]==8.0f); step(true,false,12U);
    assert(g_arm_task.control.applied_target_rad[0]==captured);
    assert(g_arm_task.control.joint_target_rad[0]==g_arm_task.joint_feedback[0].angle_rad);
    step(true,true,13U);
    assert(g_arm_task.control.applied_target_rad[0]==g_arm_task.joint_feedback[0].angle_rad);
    assert(g_arm_task.control.joint_pid[0].kp==40.0f);
}

/** @brief Enable deadlines and periodic scheduling survive millisecond wraparound. */
static void test_tick_wrap(void)
{
    uint32_t elapsed;
    uint32_t start=UINT32_MAX-2U;
    reset_fixture(0x03U); blocked_enable_mask=0x01U;
    step(false,false,start-1U); step(true,false,start);
    for(elapsed=1U;elapsed<=53U;++elapsed) { step(true,false,start+elapsed); }
    assert(FaultCode_Check(g_arm_task.motor_error[0]) == FAULT_CHECK_ENABLE);
    assert(g_arm_task.motor_error[1]==FAULT_NONE && axis_motion[1]==53U);
}

/** @brief Per-axis FE is one-shot with no enable gate, target rewrite, retry or peer interruption. */
static void test_zero_requests(void)
{
    unsigned joint, peer;
    reset_fixture(0xFFU);
    assert(!submit_zero((ArmJoint_e)-1));
    assert(!submit_zero(ARM_JOINT_COUNT));
    for (joint=0U; joint<ARM_JOINT_COUNT; ++joint) {
        reset_fixture(0xFFU); activate();
        assert(submit_parameter((ArmJoint_e)joint,DEBUG_LINK_ARM_TARGET_RAD,1.5f));
        step(true,false,3U);
        assert(submit_zero((ArmJoint_e)joint));
        assert(submit_zero((ArmJoint_e)joint));
        assert(zero_count[joint]==0U);
        step(true,false,4U);
        assert(zero_count[joint]==1U && enable_count==ARM_JOINT_COUNT);
        assert(g_arm_task.control.joint_target_rad[joint]==1.5f);
        assert(g_arm_task.control.applied_target_rad[joint]==1.5f);
        for (peer=0U; peer<ARM_JOINT_COUNT; ++peer) {
            assert(axis_motion[peer]==3U);
            assert(zero_count[peer]==(peer==joint?1U:0U));
        }
        step(true,false,5U);
        assert(zero_count[joint]==1U && axis_motion[joint]==4U);
        assert(g_arm_task.control.joint_target_rad[joint]==1.5f);
        step(false,false,6U);
        assert(submit_zero((ArmJoint_e)joint));
        step(false,false,7U);
        assert(zero_count[joint]==2U);
        fail_zero_id=joint+1U;
        assert(submit_zero((ArmJoint_e)joint));
        step(false,false,8U);
        assert(zero_count[joint]==3U && FaultCode_Check(g_arm_task.motor_error[joint]) == FAULT_CHECK_CALIBRATION);
        step(false,false,9U);
        assert(zero_count[joint]==3U);
    }
    /* No online/enable precondition is added to this explicit management request. */
    reset_fixture(0U);
    assert(submit_zero(ARM_JOINT_GRIP));
    step(false,false,0U);
    assert(zero_count[ARM_JOINT_GRIP]==1U);
}

/** @brief Run one complete production InputTask iteration, returning at the scheduler boundary. */
static void input_cycle(void)
{
    input_cycle_active = true;
    if (setjmp(input_cycle_exit) == 0) { InputTask_Run(); assert(false); }
    input_cycle_active = false;
    assert(lock_depth == 0U);
}

/** @brief Independent little-endian command producer feeding the real USB ISR/parser. */
static void usb_control(uint8_t action, uint32_t id, uint16_t sequence, uint8_t target_mask)
{
    uint8_t payload[ARM_USB_CONTROL_BYTES]={0};
    uint8_t frame[ARM_USB_CONTROL_BYTES+10U];
    const float values[8]={0.2f,0.0f,0.0f,0.0f,0.0f,0.0f,0.5f,0.0f};
    size_t length;
    unsigned i;
    payload[0]=0x78U;payload[1]=0x56U;payload[2]=0x34U;payload[3]=0x12U;
    for(i=0U;i<4U;++i) { payload[4U+i]=(uint8_t)(id>>(i*8U)); }
    payload[8]=action;payload[9]=target_mask;
    for(i=0U;i<8U;++i) {
        uint32_t bits;unsigned byte;
        memcpy(&bits,&values[i],sizeof(bits));
        for(byte=0U;byte<4U;++byte) {payload[10U+4U*i+byte]=(uint8_t)(bits>>(byte*8U));}
    }
    length=BoardLinkProtocol_Encode(ARM_USB_MESSAGE_CONTROL,sequence,payload,sizeof(payload),frame,sizeof(frame));
    assert(length==sizeof(frame));
    UsbTask_OnRx(frame,(uint32_t)length);
    usb_task_step();
}

/** @brief Both input modes use the same formal command contract; only the selected producer is consumed. */
static void test_input_source_and_contract(void)
{
    ArmTaskCommand_t command = {0}, consumed;
    ArmTaskSnapshot_t snapshot;
    float initial_kp;
    reset_fixture(0xFFU);
    initial_kp = g_arm_task.control.joint_pid[0].kp;
    assert(submit_parameter(ARM_JOINT_YAW, DEBUG_LINK_ARM_KP, 70.0f));
    assert(submit_zero(ARM_JOINT_YAW));
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_MID;
    input_cycle();
    assert(!g_arm_input.enabled && !g_arm_input.freeze_targets);
    assert(input_process_count == 1U && board_process_count == 1U);
    arm_task_read_command(&consumed);
#if ARM_INPUT_SOURCE == ARM_INPUT_SOURCE_DEBUG_LINK
    assert(consumed.kp_update_mask == 1U && consumed.kp[0] == 70.0f);
    assert(consumed.zero_request_mask == 1U);
#else
    assert(consumed.kp_update_mask == 0U && consumed.zero_request_mask == 0U);
    assert(g_debug_link_io.arm_command.kp_update_mask == 1U);
    usb_control(ARM_USB_CONTROL_STOP,1U,10U,0U);
    input_cycle(); arm_task_read_command(&consumed);
    assert(consumed.application_control && consumed.application_stop && consumed.application_lease_valid);
    usb_control(ARM_USB_CONTROL_TARGET,2U,11U,0x40U);
    input_cycle(); arm_task_read_command(&consumed);
    assert(consumed.target_update_mask == 0x40U && consumed.zero_request_mask == 0U);
    assert(consumed.joint_target_rad[ARM_JOINT_ROLL3] == 0.5f && consumed.kp_update_mask == 0U);
    assert(consumed.gripper_request.action==ARM_GRIPPER_ROLL && consumed.gripper_request_update);
    input_cycle(); arm_task_read_command(&consumed);
    assert(consumed.target_update_mask == 0U && consumed.zero_request_mask == 0U);
#endif
    /* Pending formal commands survive permission-only notifications and consume only once. */
    command.kp_update_mask = 1U; command.kp[0] = 42.0f;
    command.kd_update_mask = 2U; command.kd[1] = 1.25f;
    command.target_update_mask = 4U; command.joint_target_rad[2] = 2.0f;
    command.zero_request_mask = 8U;
    ArmTask_Notify(&command); ArmTask_Notify(NULL);
    command = (ArmTaskCommand_t){0}; ArmTask_Notify(&command);
    arm_task_read_command(&consumed);
    assert(consumed.kp_update_mask == 1U && consumed.kd_update_mask == 2U);
    assert(consumed.target_update_mask == 4U && consumed.zero_request_mask == 8U);
    assert(g_arm_task.control.joint_pid[0].kp == initial_kp);
    arm_task_control_step(&consumed, arm_task_snapshot_feedback());
    assert(g_arm_task.control.joint_pid[0].kp == 42.0f);
    assert(g_arm_task.control.joint_pid[1].kd == 1.25f);
    assert(g_arm_task.control.joint_target_rad[2] == 2.0f && zero_count[3] == 1U);
    arm_task_read_command(&consumed);
    assert((consumed.target_update_mask | consumed.kp_update_mask | consumed.kd_update_mask | consumed.zero_request_mask) == 0U);
    /* Formal callers get the same freeze and finite-value rules as the debug producer. */
    command.target_update_mask = 1U; command.joint_target_rad[0] = 9.0f;
    ArmTask_Notify(&command); command.freeze_targets = true; ArmTask_Notify(&command);
    command.freeze_targets = false; command.target_update_mask = 0U; ArmTask_Notify(&command);
    arm_task_read_command(&consumed); assert(consumed.target_update_mask == 0U);
    command.kp_update_mask = 1U; command.kp[0] = NAN; ArmTask_Notify(&command);
    arm_task_read_command(&consumed); assert(consumed.kp_update_mask == 0U);
    /* Snapshot consumers never access the owner layout and see a stable copy. */
    ArmTask_ReadSnapshot(NULL); ArmTask_ReadSnapshot(&snapshot);
    assert(snapshot.applied_target_rad[0] == g_arm_task.control.applied_target_rad[0]);
    assert(snapshot.joint_feedback[1].sequence == g_arm_task.joint_feedback[1].sequence);
    g_arm_task.control.applied_target_rad[0] = 5.0f;
    assert(snapshot.applied_target_rad[0] != 5.0f);
    /* The real InputTask retains enable edges and freeze after RC loss in either mode. */
    input_edges = RC_SWITCH_EDGE_TO_UP; input_cycle();
    assert(g_arm_input.enabled && !g_arm_input.freeze_targets);
    input_edges = 0U; input_ready = false; remote_ctrl.rc_lost = true; input_cycle();
    assert(g_arm_input.enabled && g_arm_input.freeze_targets);
    input_ready = true; remote_ctrl.rc_lost = false;
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_DOWN; input_cycle();
    assert(!g_arm_input.enabled && !g_arm_input.freeze_targets);
}

/** @brief Real formal transport, owner shaping, pair limit, duplicate lease and USB reset. */
static void test_usb_application_control(void)
{
    ArmTaskCommand_t input={.enabled=true};
    uint32_t tick;
    unsigned pair_first[2];
    float start;
    reset_fixture(0xFFU);activate();
    start=g_arm_task.joint_feedback[0].angle_rad;
    clock_ms=3U;
    usb_control(ARM_USB_CONTROL_TARGET,2U,1U,0x41U);
    assert(g_arm_usb.stats.rx_control_count==0U); /* New session must stop first. */
    usb_control(ARM_USB_CONTROL_STOP,1U,2U,0U);
    UsbTask_TakeArmCommand(&input,clock_ms);
    ArmTask_Notify(&input);arm_task_read_command(&input);
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    clock_ms=4U;usb_control(ARM_USB_CONTROL_TARGET,2U,3U,0x81U);
    UsbTask_TakeArmCommand(&input,clock_ms);
    ArmTask_Notify(&input);arm_task_read_command(&input);
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(!g_arm_application.accepted && FaultCode_Check(g_arm_application.fault_code) == FAULT_CHECK_CALIBRATION);
    assert(g_arm_application.goal[0]==start); /* Rejected gripper command cannot partly move Yaw. */
    clock_ms=5U;usb_control(ARM_USB_CONTROL_TARGET,3U,4U,0x41U);
    UsbTask_TakeArmCommand(&input,clock_ms);
    ArmTask_Notify(&input);arm_task_read_command(&input);
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(g_arm_application.accepted && g_arm_task.gripper.view.active);
    assert(fabsf(g_arm_task.control.applied_target_rad[0]-start)<0.001f);
    assert(g_arm_task.gripper.view.opposing_torque_limit_nm==initial_arm.gripper.grip_torque_limit_nm);
    g_arm_task.control.period_ms[ARM_JOINT_ROLL3]=2U;
    g_arm_task.control.period_ms[ARM_JOINT_GRIP]=5U;
    pair_first[0]=axis_motion[6];pair_first[1]=axis_motion[7];
    for(tick=6U;tick<650U;++tick) {
        unsigned axis;
        clock_ms=tick;
        for(axis=0U;axis<8U;++axis){reply(axis);}
        if(tick==50U) { usb_control(ARM_USB_CONTROL_TARGET,3U,5U,0x41U); }
        if(tick==100U) {
            uint32_t received_at=g_arm_usb.session.control_time_ms;
            usb_control(ARM_USB_CONTROL_TARGET,3U,5U,0x41U);
            assert(g_arm_usb.session.control_time_ms==received_at); /* Exact duplicate cannot renew. */
        }
        UsbTask_TakeArmCommand(&input,clock_ms);
        assert(!input.application_request_update);
        if (tick >= 50U) { assert(input.application_lease_valid == (tick <= 250U)); }
        ArmTask_Notify(&input);arm_task_read_command(&input);
        arm_task_control_step(&input,arm_task_snapshot_feedback());
        if(tick<=15U) {
            assert(axis_motion[6]-pair_first[0]==(tick-5U)/5U);
            assert(axis_motion[7]-pair_first[1]==(tick-5U)/5U);
        }
    }
    assert(g_arm_application.stopping && !g_arm_application.lease_valid);
    assert(g_arm_application.velocity[0] == 0.0f);
    assert(g_arm_task.control.applied_target_rad[0] > start);
    assert(g_arm_task.control.applied_target_rad[0] < g_arm_application.requested_goal[0]);
    assert(g_arm_task.gripper.view.phase==ARM_GRIPPER_FAILED && FaultCode_Check(g_arm_task.gripper.view.fault_code) == FAULT_CHECK_LEASE);
    UsbTask_OnReset();
    UsbTask_TakeArmCommand(&input,clock_ms);
    assert(!input.application_lease_valid);
}

/** @brief Test the real InputTask/DebugLink/ArmTask and both drivers without hardware IO. */
/** @brief The formal grip angle request is accepted without an opening reference and never becomes STOP. */
static void test_usb_drive_target(void)
{
    ArmTaskCommand_t input={.enabled=true};
    reset_fixture(0xFFU);activate();clock_ms=3U;
    usb_control(ARM_USB_CONTROL_STOP,1U,1U,0U);
    UsbTask_TakeArmCommand(&input,clock_ms);
    ArmTask_Notify(&input);arm_task_read_command(&input);
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    clock_ms=4U;usb_control(ARM_USB_CONTROL_DRIVE_TARGET,2U,2U,0xC0U);
    UsbTask_TakeArmCommand(&input,clock_ms);
    assert(!input.application_stop && input.gripper_request_update);
    assert(input.gripper_request.action==ARM_GRIPPER_DRIVE_TARGET && input.gripper_request.value==0.0f);
    ArmTask_Notify(&input);arm_task_read_command(&input);
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(g_arm_application.accepted && g_arm_task.gripper.view.active && !g_arm_task.gripper.view.homed);
    assert(g_arm_task.gripper.goal_roll_rad==0.5f && g_arm_task.gripper.goal_coordinate_rad==-0.5f);
    clock_ms=5U;usb_control(ARM_USB_CONTROL_DRIVE_TARGET,2U,3U,0xC0U);
    UsbTask_TakeArmCommand(&input,clock_ms);
    assert(!input.application_request_update && zero_count[7]==0U);
}

/** @brief 两轴各自容忍偶发发帧失败，成功后清零；连续失败终止联动但不额外失能。 */
static void test_gripper_failure_does_not_disable_pair(void)
{
    ArmTaskCommand_t input={.enabled=true,.gripper_lease_valid=true,.gripper_request_update=true,
        .gripper_request={.action=ARM_GRIPPER_DRIVE_TARGET,.id=1U,.value=1.0f,
            .speed_rad_s=0.5f,.acceleration_rad_s2=1.0f}};
    unsigned failed, roll_disable, grip_disable, attempt;
    for (failed=6U;failed<=7U;++failed)
    {
        reset_fixture(0xFFU);activate();input.gripper_request_update=true;
        g_arm_task.gripper.view.homed = true;
        g_arm_task.gripper.view.closed_coordinate_rad = 1.0f;
        roll_disable=axis_disable[6];grip_disable=axis_disable[7];
        fail_id=failed+1U;clock_ms=3U;reply(6U);reply(7U);
        arm_task_control_step(&input,arm_task_snapshot_feedback());
        assert(g_arm_task.gripper.view.active && FaultCode_Check(g_arm_task.motor_error[failed]) == FAULT_CHECK_QUEUE);
        assert(g_arm_motion_schedule[failed].pair_send_failures==1U);
        input.gripper_request_update=false;clock_ms=4U;reply(6U);reply(7U);
        arm_task_control_step(&input,arm_task_snapshot_feedback());
        assert(g_arm_task.gripper.view.active && g_arm_motion_schedule[failed].pair_send_failures==0U);
        for (attempt=1U;attempt<=3U;++attempt)
        {
            fail_id=failed+1U;clock_ms=4U+attempt;reply(6U);reply(7U);
            arm_task_control_step(&input,arm_task_snapshot_feedback());
            if (attempt<3U) { assert(g_arm_task.gripper.view.active); }
        }
        assert(FaultCode_Check(g_arm_task.gripper.view.fault_code) == FAULT_CHECK_QUEUE && !g_arm_task.gripper.view.active);
        assert(g_arm_task.gripper.view.homed && g_arm_task.gripper.view.closed_coordinate_rad == 1.0f);
        clock_ms = 8U; reply(6U); reply(7U);
        arm_task_control_step(&input, arm_task_snapshot_feedback());
        assert(!g_arm_task.gripper.view.active);
        assert(axis_disable[6]==roll_disable && axis_disable[7]==grip_disable);
    }
}

/** @brief 真实 USB 解码、任务交接及夹爪状态机一次性应用九项归零参数。 */
static void test_usb_home_parameters(void)
{
    ArmTaskCommand_t input={.enabled=true};
    uint8_t payload[ARM_USB_HOME_CONTROL_BYTES]={0},frame[ARM_USB_HOME_CONTROL_BYTES+10U];
    const float values[7]={0.3f,0.6f,1.0f,0.4f,0.02f,2.0f,0.2f};
    size_t length;unsigned i;
    reset_fixture(0xFFU);activate();clock_ms=3U;
    usb_control(ARM_USB_CONTROL_STOP,1U,1U,0U);
    UsbTask_TakeArmCommand(&input,clock_ms);
    ArmTask_Notify(&input);arm_task_read_command(&input);
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    payload[0]=0x78U;payload[1]=0x56U;payload[2]=0x34U;payload[3]=0x12U;
    payload[4]=2U;payload[8]=ARM_USB_CONTROL_HOME;
    for(i=0U;i<7U;++i){memcpy(&payload[42U+i*4U],&values[i],4U);}
    payload[70]=100U;payload[74]=0x88U;payload[75]=0x13U;
    length=BoardLinkProtocol_Encode(ARM_USB_MESSAGE_CONTROL,2U,payload,sizeof(payload),frame,sizeof(frame));
    assert(length==sizeof(frame));clock_ms=4U;
    UsbTask_OnRx(frame,(uint32_t)length);usb_task_step();
    UsbTask_TakeArmCommand(&input,clock_ms);
    assert(input.gripper_request_update && input.gripper_request.home_parameters_present);
    assert(input.gripper_request.home_contact_duration_ms==100U && input.gripper_request.home_timeout_ms==5000U);
    ArmTask_Notify(&input);arm_task_read_command(&input);
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(g_arm_task.gripper.view.phase==ARM_GRIPPER_SEEKING);
    assert(g_arm_task.gripper.home_speed_rad_s==0.3f && g_arm_task.gripper.home_max_travel_rad==2.0f);
    assert(g_arm_task.gripper.view.opposing_torque_limit_nm==1.0f && g_arm_task.gripper.contact_duration_ms==100U);
}

/** @brief Verify installed J4340 and J4310 CAN mappings through joint commands and feedback. */
static void test_dm_joint_mapping(void)
{
    static const struct {
        ArmJoint_e joint;
        uint32_t rx_id;
        uint8_t status_id;
        float requested_joint_torque;
        uint16_t torque_code;
        uint16_t speed_code;
        float joint_speed;
        float joint_torque;
    } cases[] = {
        {ARM_JOINT_YAW,    0x11U, 0x11U, 28.0f, 0xBFFU, 0xBFFU,   5.0f,  56.0f},
        {ARM_JOINT_ROLL1,  0x13U, 0x13U, 28.0f, 0xD98U, 0x9FFU,  10.0f,  40.0f},
        {ARM_JOINT_ROLL2,  0x15U, 0x15U, 10.0f, 0xE65U, 0x8AAU,  30.0f,  12.5f},
        {ARM_JOINT_PITCH3, 0x16U, 0x16U, 10.0f, 0x199U, 0x754U, -30.0f, -12.5f},
    };
    reset_fixture(0xFFU);
    activate();
    g_arm_torque.mode = ARM_TORQUE_GRAVITY_ONLY;
    for (size_t i = 0U; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        ArmJoint_e joint = cases[i].joint;
        FDCAN_RxHeaderTypeDef header = {.Identifier = cases[i].rx_id,
            .IdType = FDCAN_STANDARD_ID, .RxFrameType = FDCAN_DATA_FRAME,
            .DataLength = FDCAN_DLC_BYTES_8, .FDFormat = FDCAN_CLASSIC_CAN,
            .BitRateSwitch = FDCAN_BRS_OFF};
        uint8_t feedback[8] = {cases[i].status_id, 0x80U, 0x00U, 0xFFU, 0xFFU, 0xFFU, 25U, 25U};
        FDCAN_HandleTypeDef *bus = joint == ARM_JOINT_YAW ? &hfdcan1 : &hfdcan2;
        g_arm_application.timed_reference = true;
        g_arm_application.reference_velocity[joint] = 2.5f;
        /* Yaw halves joint torque at the module, and Pitch3 reverses torque and speed. */
        assert(arm_task_send_motion(joint, false, cases[i].requested_joint_torque) == FAULT_NONE);
        assert(last_motion[joint][2] == (uint8_t)(cases[i].speed_code >> 4));
        assert((last_motion[joint][3] >> 4) == (cases[i].speed_code & 0x0FU));
        assert((last_motion[joint][6] & 0x0FU) == (cases[i].torque_code >> 8));
        assert(last_motion[joint][7] == (uint8_t)cases[i].torque_code);
        for (int sign = 1; sign >= -1; sign -= 2)
        {
            uint16_t end_code = (float)sign * cases[i].joint_torque > 0.0f ? 0xFFFU : 0U;
            assert(arm_task_send_motion(joint, false, (float)sign * 60.0f) == FAULT_NONE);
            assert((last_motion[joint][6] & 0x0FU) == (end_code >> 8));
            assert(last_motion[joint][7] == (uint8_t)end_code);
            if (sign < 0) { memset(&feedback[3], 0, 3U); }
            ArmTask_OnCanRx(bus, &header, feedback, sizeof(feedback));
            (void)arm_task_snapshot_feedback();
            assert(g_arm_task.joint_feedback[joint].velocity_rad_s == (float)sign * cases[i].joint_speed);
            assert(g_arm_task.joint_feedback[joint].torque_nm == (float)sign * cases[i].joint_torque);
        }
    }
}

/** @brief Golden motor targets, coordinate roundtrip and RS05 continuous-loop boundaries. */
static void test_transmission_and_continuous_roll(void)
{
    const float scales[8] = {2.0f,1.0f,1.0f,-1.0f,1.0f,-1.0f,-2.0f,-1.0f};
    float configured_roll_kp;
    unsigned joint;
    reset_fixture(0xFFU); activate();
    configured_roll_kp=g_arm_task.control.joint_pid[6].kp;
    for (joint=0U; joint<8U; ++joint) {
        ArmJointFeedback_t *raw=&g_arm_task.motor_feedback[joint];
        ArmJointFeedback_t *q=&g_arm_task.joint_feedback[joint];
        assert(fabsf(q->angle_rad*scales[joint]-raw->angle_rad)<0.00001f);
        assert(fabsf(q->velocity_rad_s*scales[joint]-raw->velocity_rad_s)<0.00001f);
        assert(fabsf(q->torque_nm-raw->torque_nm*scales[joint])<0.00001f);
        assert(q->sequence==raw->sequence && q->received_time_ms==raw->received_time_ms);
        g_arm_task.control.joint_target_rad[joint]=0.5f;
    }
    step(true,false,3U);
    for (joint=0U; joint<6U; ++joint) {
        unsigned encoded=((unsigned)last_motion[joint][0]<<8U)|last_motion[joint][1];
        float motor=(float)encoded/65535.0f*25.0f-12.5f;
        assert(fabsf(motor-0.5f*scales[joint])<0.0004f);
    }
    /* RS05 internal PD is off: H7 owns the unwrapped position error and retains the configured gains. */
    assert((last_motion[6][3]&0x0FU)==0U && last_motion[6][4]==0U);
    assert(last_motion[6][5]==0U && (last_motion[6][6]&0xF0U)==0U);
    assert(g_arm_task.control.joint_pid[6].kp==configured_roll_kp);
    g_arm_task.control.joint_target_rad[6]=30.0f;
    step(true,false,4U);
    assert(g_arm_task.control.applied_target_rad[6]==30.0f);
    assert(g_arm_task.control.joint_pid[6].kp==configured_roll_kp);
    /* Cross both ends of the periodic feedback without a turn-sized discontinuity. */
    reset_fixture(0xFFU); position_code[6]=65500U; activate();
    {
        float before=g_arm_task.joint_feedback[6].angle_rad;
        position_code[6]=35U; step(true,false,3U);
        float delta=g_arm_task.joint_feedback[6].angle_rad-before;
        assert(delta<0.0f && delta>-0.03f);
        assert(g_arm_task.motor_feedback[6].angle_rad<-12.5f);
        position_code[6]=65500U; step(true,false,4U);
        assert(fabsf(g_arm_task.joint_feedback[6].angle_rad-before)<0.0001f);
    }
    /* Long loss discards historical turns, restores observation and cancels old targets. */
    clock_ms=1000U; reply(6U); reply(7U); (void)arm_task_snapshot_feedback();
    assert(g_arm_task.joint_feedback[6].valid && g_arm_task.joint_feedback[7].valid);
    assert(!g_arm_pair_rebase_pending);
    assert(g_arm_task.rs05_motor[0].enable.state==RS05_ENABLE_DISABLED && g_arm_task.rs05_motor[1].enable.state==RS05_ENABLE_DISABLED);
    assert(fabsf(g_arm_task.joint_feedback[6].angle_rad*scales[6]-g_arm_task.motor_feedback[6].angle_rad)<0.00001f);
}

/** @brief Known closure survives recovery; both axes choose a branch with the same opening. */
static void test_rs05_pair_recovery(void)
{
    const float period=25.1327412287f;
    const float half_period=12.5663706144f;
    float coordinate, closed, raw_roll, raw_grip;
    reset_fixture(0xFFU);activate();
    /* Establish a valid existing calibration on a different historical roll branch. */
    g_arm_task.rs05_motor[0].continuous.continuous_rad+=period;
    (void)arm_task_snapshot_feedback();
    coordinate=g_arm_task.joint_feedback[7].angle_rad-g_arm_task.joint_feedback[6].angle_rad;
    closed=coordinate+4.3f;
    g_arm_task.gripper.view.homed=true;
    g_arm_task.gripper.view.closed_coordinate_rad=closed;
    g_arm_task.gripper.view.active=true;
    g_arm_task.gripper.view.request_id=42U;
    g_arm_task.gripper.view.phase=ARM_GRIPPER_MOVING;
    g_arm_task.gripper.coordinate_velocity_rad_s=0.4f;
    g_arm_application.accepted=true;g_arm_application.target_mask=0xC0U;
    clock_ms=1000U;reply(6U);reply(7U);(void)arm_task_snapshot_feedback();
    raw_roll=g_arm_task.motor_feedback[6].angle_rad;
    raw_grip=g_arm_task.motor_feedback[7].angle_rad;
    assert(!g_arm_pair_rebase_pending);
    assert(g_arm_task.joint_feedback[6].valid && g_arm_task.joint_feedback[7].valid);
    assert(fabsf(g_arm_task.joint_feedback[6].angle_rad-raw_roll/-2.0f+half_period)<0.00001f);
    assert(fabsf(g_arm_task.joint_feedback[7].angle_rad-raw_grip/-1.0f)<0.00001f);
    assert(g_arm_task.gripper.view.homed);
    assert(g_arm_task.gripper.view.closed_coordinate_rad==closed);
    assert(!g_arm_task.gripper.view.active && g_arm_task.gripper.view.request_id==42U);
    assert(g_arm_task.gripper.coordinate_velocity_rad_s==0.0f && !g_arm_application.accepted);
    coordinate=g_arm_task.joint_feedback[7].angle_rad-g_arm_task.joint_feedback[6].angle_rad;
    assert(fabsf((coordinate-closed)/-8.6f-0.5f)<0.00001f);
    assert(g_arm_task.control.joint_target_rad[6]==g_arm_task.joint_feedback[6].angle_rad);
    assert(g_arm_task.control.joint_target_rad[7]==g_arm_task.joint_feedback[7].angle_rad);
    /* A single returning axis remains observable while the pair waits for its other member. */
    reset_fixture(0xFFU);activate();clock_ms=1000U;reply(6U);(void)arm_task_snapshot_feedback();
    assert(g_arm_pair_rebase_pending && g_arm_task.joint_feedback[6].valid && !g_arm_task.joint_feedback[7].valid);
    g_arm_application.accepted=true;g_arm_application.target_mask=1U;
    clock_ms=1001U;reply(7U);(void)arm_task_snapshot_feedback();
    assert(!g_arm_pair_rebase_pending && g_arm_task.joint_feedback[7].valid);
    assert(g_arm_application.accepted); /* Independent DM action is not cancelled by pending pair recovery. */
    /* An inconsistent known opening cannot be guessed, but raw/converted angle observation stays live. */
    reset_fixture(0xFFU);activate();
    coordinate=g_arm_task.joint_feedback[7].angle_rad-g_arm_task.joint_feedback[6].angle_rad;
    g_arm_task.gripper.view.homed=true;g_arm_task.gripper.view.closed_coordinate_rad=coordinate+10.0f;
    clock_ms=1000U;reply(6U);reply(7U);(void)arm_task_snapshot_feedback();
    assert(g_arm_pair_rebase_pending);
    assert(g_arm_task.joint_feedback[6].valid && g_arm_task.joint_feedback[7].valid);
    assert(g_arm_task.gripper.view.homed && g_arm_task.gripper.view.closed_coordinate_rad==coordinate+10.0f);
    position_code[7]=(uint16_t)(position_code[7]-14858U);
    clock_ms=1001U;reply(6U);reply(7U);(void)arm_task_snapshot_feedback();
    assert(!g_arm_pair_rebase_pending); /* New consistent evidence recovers without reboot or zero command. */
    assert(zero_count[6]==0U && zero_count[7]==0U);
}

/** @brief Control-side limits ignore raw encoder wrapping and precede reverse/ratio encoding. */
static void test_control_limits(void)
{
    ArmTransmission_t config = {.ratio=2.0f,.reversed=true,.control_min_rad=-2.0f,.control_max_rad=3.0f};
    float target = 10.0f;
    assert(arm_task_limit_control_target(&config,1.0f,&target) && target==3.0f);
    assert(target * -config.ratio == -6.0f); /* 3rad control boundary is -6rad at this motor. */
    target=-10.0f;
    assert(arm_task_limit_control_target(&config,1.0f,&target) && target==-2.0f);
    target=4.1f;
    assert(arm_task_limit_control_target(&config,4.0f,&target) && target==4.0f);
    target=3.9f;
    assert(arm_task_limit_control_target(&config,4.0f,&target) && target==3.9f);
    /* RS05 limits now belong to the cumulative control branch, even beyond one encoder period. */
    config.control_min_rad=20.0f;config.control_max_rad=30.0f;target=35.0f;
    assert(arm_task_limit_control_target(&config,26.0f,&target) && target==30.0f);
    config.control_min_rad=31.0f;target=1.0f;
    assert(!arm_task_limit_control_target(&config,26.0f,&target) && target==1.0f);
    config.control_min_rad=NAN;
    assert(!arm_task_limit_control_target(&config,26.0f,&target) && target==1.0f);
    config.control_min_rad=-INFINITY;config.control_max_rad=INFINITY;target=100.0f;
    assert(arm_task_limit_control_target(&config,25.0f,&target) && target==100.0f);
    target=NAN;
    assert(!arm_task_limit_control_target(&config,25.0f,&target) && isnan(target));
}

/** @brief Formal USB zero is consumed once and uses the existing driver command path. */
static void test_usb_zero(void)
{
    ArmTaskCommand_t input={.enabled=true};
    reset_fixture(0xFFU);activate();clock_ms=3U;
    usb_control(ARM_USB_CONTROL_STOP,1U,1U,0U);
    UsbTask_TakeArmCommand(&input,clock_ms);
    ArmTask_Notify(&input);arm_task_read_command(&input);
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    clock_ms=4U;usb_control(ARM_USB_CONTROL_SET_ZERO,2U,2U,0x80U);
    UsbTask_TakeArmCommand(&input,clock_ms);
    assert(input.zero_request_mask==0x80U && input.target_update_mask==0U);
    assert(!input.application_request_update && input.enabled);
    assert(g_arm_usb.session.control_time_ms==3U && g_arm_usb.rx_data.control.action==ARM_USB_CONTROL_STOP);
    ArmTask_Notify(&input);arm_task_read_command(&input);
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(zero_count[7]==1U && zero_count[0]==0U);
    clock_ms=5U;usb_control(ARM_USB_CONTROL_SET_ZERO,2U,3U,0x80U);
    UsbTask_TakeArmCommand(&input,clock_ms);
    assert(input.zero_request_mask==0U);
    ArmTask_Notify(&input);arm_task_read_command(&input);
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(zero_count[7]==1U);
}

/** @brief USB independent motor targets need only that motor, and never start pair control. */
static void test_usb_independent_motors(void)
{
    unsigned selected, tick;
    for (selected=0U; selected<ARM_JOINT_COUNT; ++selected)
    {
        ArmTaskCommand_t input={.enabled=true};
        reset_fixture((uint16_t)(1U<<selected));activate();clock_ms=3U;
        usb_control(ARM_USB_CONTROL_STOP,1U,1U,0U);
        UsbTask_TakeArmCommand(&input,clock_ms);ArmTask_Notify(&input);arm_task_read_command(&input);
        arm_task_control_step(&input,arm_task_snapshot_feedback());
        clock_ms=4U;usb_control(ARM_USB_CONTROL_MOTOR_TARGET,2U,2U,(uint8_t)(1U<<selected));
        UsbTask_TakeArmCommand(&input,clock_ms);
        assert(input.application_motor_debug && !input.application_stop && !input.gripper_request_update);
        assert(input.target_update_mask==(uint8_t)(1U<<selected) && input.joint_target_rad[selected]==0.0f);
        ArmTask_Notify(&input);arm_task_read_command(&input);arm_task_control_step(&input,arm_task_snapshot_feedback());
        assert(g_arm_application.accepted && g_arm_application.motor_debug && !g_arm_task.gripper.view.active);
        assert(g_arm_application.goal[selected]==0.0f);
        for(tick=5U; tick<20U; ++tick)
        {
            clock_ms=tick;reply(selected);
            UsbTask_TakeArmCommand(&input,clock_ms);ArmTask_Notify(&input);arm_task_read_command(&input);
            arm_task_control_step(&input,arm_task_snapshot_feedback());
        }
        assert(g_arm_application.accepted && !g_arm_task.gripper.view.active);
        assert(axis_motion[selected]>5U && axis_motion[(selected+1U)%8U]==0U);
    }
    for(selected=ARM_JOINT_ROLL3;selected<ARM_JOINT_COUNT;++selected)
    {
        ArmTaskCommand_t input={.enabled=true};
        unsigned other=selected==ARM_JOINT_ROLL3 ? ARM_JOINT_GRIP : ARM_JOINT_ROLL3;
        float held;
        reset_fixture(0xC0U);activate();held=g_arm_task.control.applied_target_rad[other];clock_ms=3U;
        usb_control(ARM_USB_CONTROL_STOP,1U,1U,0U);
        UsbTask_TakeArmCommand(&input,clock_ms);ArmTask_Notify(&input);arm_task_read_command(&input);
        arm_task_control_step(&input,arm_task_snapshot_feedback());
        clock_ms=4U;usb_control(ARM_USB_CONTROL_MOTOR_TARGET,2U,2U,(uint8_t)(1U<<selected));
        for(tick=4U;tick<30U;++tick)
        {
            clock_ms=tick;reply(selected);reply(other);
            UsbTask_TakeArmCommand(&input,clock_ms);ArmTask_Notify(&input);arm_task_read_command(&input);
            arm_task_control_step(&input,arm_task_snapshot_feedback());
            assert(g_arm_application.accepted && !g_arm_task.gripper.view.active);
            assert(g_arm_task.control.applied_target_rad[other]==held);
        }
        assert(g_arm_task.control.applied_target_rad[selected]!=g_arm_task.joint_feedback[selected].angle_rad);
        /* STOP retains independent shaping until braking completes, without entering pair mode. */
        clock_ms=30U;usb_control(ARM_USB_CONTROL_STOP,3U,3U,0U);
        UsbTask_TakeArmCommand(&input,clock_ms);ArmTask_Notify(&input);arm_task_read_command(&input);
        arm_task_control_step(&input,arm_task_snapshot_feedback());
        assert(g_arm_application.motor_debug && g_arm_application.stopping && !g_arm_task.gripper.view.active);
        /* Only a center-panel Roll3 action enables pair following again. */
        clock_ms=31U;usb_control(ARM_USB_CONTROL_TARGET,4U,4U,0x40U);
        UsbTask_TakeArmCommand(&input,clock_ms);ArmTask_Notify(&input);arm_task_read_command(&input);
        arm_task_control_step(&input,arm_task_snapshot_feedback());
        assert(!g_arm_application.motor_debug && g_arm_task.gripper.view.active);
    }
}

/** @brief A new single-axis experiment brakes old-axis motion using its own H7 limits. */
static void test_single_axis_replaces_previous_motion(void)
{
    ArmTaskCommand_t input={.enabled=true,.application_control=true,.application_lease_valid=true,
        .application_session=1U,.application_request_id=1U,.application_request_update=true,
        .application_motor_debug=true,.target_update_mask=0x02U};
    unsigned tick,axis;
    float held=0.0f;
    bool stopped=false;
    reset_fixture(0xFEU);activate();
    g_arm_task.control.motion_limit[1].speed_rad_s=0.2f;
    g_arm_task.control.motion_limit[1].acceleration_rad_s2=0.4f;
    g_arm_task.control.motion_limit[2].speed_rad_s=0.8f;
    g_arm_task.control.motion_limit[2].acceleration_rad_s2=1.2f;
    input.joint_target_rad[1]=1.5f;
    for(tick=3U;tick<=25U;++tick)
    {
        clock_ms=tick;for(axis=1U;axis<8U;++axis){reply(axis);}
        arm_task_control_step(&input,arm_task_snapshot_feedback());
        input.application_request_update=false;input.target_update_mask=0U;
    }
    assert(g_arm_application.velocity[1]>0.0f);
    input.application_request_update=true;input.application_request_id=2U;
    input.target_update_mask=0x04U;input.joint_target_rad[2]=1.5f;
    for(tick=26U;tick<=100U;++tick)
    {
        float previous=g_arm_application.velocity[1];
        clock_ms=tick;for(axis=1U;axis<8U;++axis){reply(axis);}
        arm_task_control_step(&input,arm_task_snapshot_feedback());
        input.application_request_update=false;input.target_update_mask=0U;
        assert(g_arm_application.velocity[1]<=previous);
        assert(g_arm_application.velocity[2]<=0.8f);
        if(g_arm_application.velocity[1]==0.0f)
        {
            if(!stopped){held=g_arm_task.control.applied_target_rad[1];stopped=true;}
            assert(g_arm_task.control.applied_target_rad[1]==held);
            assert(g_arm_application.goal[1]!=1.5f);
        }
    }
    assert(stopped && g_arm_application.velocity[2]>0.0f);
    assert(g_arm_application.accepted && FaultCode_Check(g_arm_task.motor_error[0]) == FAULT_CHECK_FEEDBACK);
    /* Invalid per-motor configuration is rejected by H7, never silently overridden by the Pi. */
    g_arm_task.control.motion_limit[2].speed_rad_s=0.0f;
    input.application_request_update=true;input.application_request_id=3U;input.target_update_mask=0x04U;
    clock_ms=101U;reply(2U);arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(!g_arm_application.accepted && FaultCode_Check(g_arm_application.fault_code) == FAULT_CHECK_PARAMETERS);
}

/** @brief 关闭插值可接受无效限速参数，停止时保留上一个目标。 */
static void test_motion_limit_switch(void)
{
    ArmTaskCommand_t input={.enabled=true,.application_control=true,.application_lease_valid=true,
        .application_session=1U,.application_request_id=1U,.application_request_update=true,
        .application_motor_debug=true,.target_update_mask=0x02U};
    reset_fixture(0xFFU);activate();
    g_arm_task.control.motion_limit_enabled=false;
    g_arm_task.control.motion_limit[1].speed_rad_s=0.0f;
    g_arm_task.control.motion_limit[1].acceleration_rad_s2=0.0f;
    input.joint_target_rad[1]=1.0f;
    clock_ms=3U;reply(1U);arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(g_arm_application.accepted && g_arm_application.position[1]==1.0f);
    assert(g_arm_application.velocity[1]==0.0f);
    input.application_request_update=false;input.application_lease_valid=false;
    clock_ms=4U;reply(1U);arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(!g_arm_application.accepted && g_arm_application.position[1]==1.0f);
    assert(g_arm_application.goal[1]==g_arm_application.position[1]);
    g_arm_task.control.motion_limit_enabled=true;
    input.application_lease_valid=true;input.application_request_update=true;input.application_request_id=2U;
    clock_ms=5U;reply(1U);arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(!g_arm_application.accepted && FaultCode_Check(g_arm_application.fault_code) == FAULT_CHECK_PARAMETERS);
}

/** @brief SW2使能且无USB运动请求时，各轴目标不得跟随后续反馈漂移。 */
static void test_enable_holds_initial_position(void)
{
    ArmTaskCommand_t input={.enabled=true,.application_control=true,.application_lease_valid=false};
    float held[ARM_JOINT_COUNT];
    unsigned joint;
    reset_fixture(0xFFU);activate();
    clock_ms=3U;
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { reply(joint); }
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { held[joint]=g_arm_task.control.joint_target_rad[joint]; }
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { position_code[joint]=(uint16_t)(position_code[joint]+300U); }
    clock_ms=4U;
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { reply(joint); }
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint)
    {
        assert(fabsf(g_arm_task.joint_feedback[joint].angle_rad-held[joint])>0.01f);
        assert(fabsf(g_arm_task.control.joint_target_rad[joint]-held[joint])<0.001f);
    }
    /* 再失能、改变反馈并重新使能，应重新捕获新位置，而非恢复旧目标。 */
    input.enabled=false;clock_ms=5U;
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { reply(joint); }
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    input.enabled=true;
    for(clock_ms=6U;clock_ms<=8U;++clock_ms)
    {
        for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { reply(joint); }
        arm_task_control_step(&input,arm_task_snapshot_feedback());
    }
    assert(fabsf(g_arm_task.control.joint_target_rad[1]-held[1])>0.01f);
    held[1]=g_arm_task.control.joint_target_rad[1];position_code[1]+=300U;
    for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { reply(joint); }
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(fabsf(g_arm_task.control.joint_target_rad[1]-held[1])<0.001f);
}

/** @brief STOP保留减速后的目标，下一次普通动作从该目标平滑起步。 */
static void test_stop_keeps_braked_target(bool rc_loss)
{
    ArmTaskCommand_t input={.enabled=true,.application_control=true,.application_lease_valid=true,
        .application_session=1U,.application_request_id=1U,.application_request_update=true,
        .application_motor_debug=true,.target_update_mask=0x02U};
    unsigned joint;float held, before_stop;uint32_t tick;
    reset_fixture(0xFFU);activate();input.joint_target_rad[1]=1.5f;
    for(tick=3U;tick<35U;++tick)
    {
        clock_ms=tick;for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { reply(joint); }
        arm_task_control_step(&input,arm_task_snapshot_feedback());input.application_request_update=false;
    }
    assert(g_arm_application.velocity[1]>0.0f);
    before_stop = g_arm_task.control.applied_target_rad[1];
    float gravity_before = fabsf(g_arm_torque.gravity[ARM_JOINT_PITCH1]);
    assert(gravity_before > 0.1f);
    input.freeze_targets = rc_loss;
    input.application_stop = input.application_request_update = !rc_loss;
    input.application_request_id = 2U;
    input.target_update_mask = 0U;
    for(;tick<100U;++tick)
    {
        clock_ms=tick;for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { reply(joint); }
        arm_task_control_step(&input,arm_task_snapshot_feedback());input.application_request_update=false;
        if (g_arm_application.velocity[1] != 0.0f) { assert(!g_arm_application.completed); }
        if (rc_loss)
        {
            assert(!g_arm_application.accepted);
            assert(fabsf(g_arm_torque.gravity[ARM_JOINT_PITCH1]) >= gravity_before - 0.001f);
        }
    }
    assert(g_arm_application.completed == !rc_loss && g_arm_application.velocity[1]==0.0f);
    assert(g_arm_task.control.applied_target_rad[1] > before_stop);
    assert(g_arm_task.control.applied_target_rad[1] < 1.5f);
    held=g_arm_task.control.joint_target_rad[1];position_code[1]+=300U;
    for(;tick<104U;++tick)
    {
        clock_ms=tick;for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { reply(joint); }
        arm_task_control_step(&input,arm_task_snapshot_feedback());
        assert(fabsf(g_arm_task.control.joint_target_rad[1]-held)<0.001f);
    }
    /* Restoring permission alone must leave the braked target in place. */
    input.freeze_targets = false;
    input.application_stop = false;
    clock_ms = tick++;
    arm_task_control_step(&input, arm_task_snapshot_feedback());
    assert(fabsf(g_arm_task.control.applied_target_rad[1] - held) < 0.001f);
    input.application_request_update=true;input.application_request_id=3U;
    input.target_update_mask=0x02U;input.joint_target_rad[1]=1.7f;
    clock_ms=tick++;for(joint=0U;joint<ARM_JOINT_COUNT;++joint) { reply(joint); }
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(g_arm_application.accepted && !g_arm_application.stopping);
    assert(fabsf(g_arm_task.control.applied_target_rad[1]-held)<0.001f);
}

/** Exercise both real owners together; lost point zero and its lost ACK cannot restart a segment. */
static void test_stream_motor_owner_progress(void)
{
    ArmTaskCommand_t input = {.enabled=true};
    reset_fixture(0xFFU);
    activate();
    g_arm_task.gripper.view.homed = true;
    clock_ms = 3U;
    usb_control(ARM_USB_CONTROL_STOP, 1U, 1U, 0U);
    UsbTask_TakeArmCommand(&input, clock_ms);
    ArmTask_Notify(&input);
    arm_task_read_command(&input);
    arm_task_control_step(&input, arm_task_snapshot_feedback());
    assert(g_arm_application.completed);
    uint8_t key[72] = {0x78,0x56,0x34,0x12,2};
    memcpy(key+16U, g_arm_task.control.applied_target_rad, 7U*sizeof(float));
    uint8_t delta[18] = {0x78,0x56,0x34,0x12,2,0,0,0,1,0,0,0,20};
    uint8_t wire[82];
    size_t length = BoardLinkProtocol_Encode(ARM_USB_MESSAGE_DELTA,2U,delta,sizeof(delta),wire,sizeof(wire));
    UsbTask_OnRx(wire,(uint32_t)length);
    usb_task_step();
    assert(g_arm_usb.stream.received == 0U && g_arm_application.request_id == 1U);
    length = BoardLinkProtocol_Encode(ARM_USB_MESSAGE_POINT,3U,key,sizeof(key),wire,sizeof(wire));
    UsbTask_OnRx(wire,(uint32_t)length);
    unsigned applied_requests = 0;
    for (clock_ms=4U; clock_ms<=175U; clock_ms++)
    {
        for (unsigned j=0;j<ARM_JOINT_COUNT;j++) { reply(j); }
        if (clock_ms == 13U)
        {
            length = BoardLinkProtocol_Encode(ARM_USB_MESSAGE_POINT,4U,key,sizeof(key),wire,sizeof(wire));
            UsbTask_OnRx(wire,(uint32_t)length);
        }
        usb_task_step();
        UsbTask_TakeArmCommand(&input,clock_ms);
        if (input.application_request_update) { applied_requests++; }
        ArmTask_Notify(&input);
        arm_task_read_command(&input);
        arm_task_control_step(&input,arm_task_snapshot_feedback());
    }
    assert(applied_requests == 2U && g_arm_usb.stream.applied == 2U &&
           g_arm_application.accepted && g_arm_application.timed_reference);
    usb_control(ARM_USB_CONTROL_STOP,4U,5U,0U);
    length = BoardLinkProtocol_Encode(ARM_USB_MESSAGE_POINT,6U,key,sizeof(key),wire,sizeof(wire));
    UsbTask_OnRx(wire,(uint32_t)length);
    usb_task_step();
    UsbTask_TakeArmCommand(&input,clock_ms);
    assert(input.application_stop && input.application_request_id == 4U &&
           g_arm_usb.stream.phase == ARM_USB_STREAM_CLOSED);
}

/** @brief 定时轨迹结束后，H7 仍发送七关节及夹爪的末帧目标。 */
static void test_timed_stop_holds_all_axes(void)
{
    ArmTaskCommand_t input = {.enabled = true, .application_control = true, .application_session = 1U,
        .application_lease_valid = true, .gripper_lease_valid = true};
    float start[ARM_JOINT_COUNT];
    float held[ARM_JOINT_COUNT];
    unsigned sends[ARM_JOINT_COUNT];
    reset_fixture(0xFFU);
    activate();
    g_arm_task.gripper.view.homed = true;
    input.application_stop = input.application_request_update = input.gripper_request_update = true;
    input.application_request_id = 1U;
    input.gripper_request = (ArmGripperRequest_t){.id = 1U, .action = ARM_GRIPPER_STOP};
    clock_ms = 3U;
    arm_task_control_step(&input, arm_task_snapshot_feedback());
    assert(g_arm_application.completed);
    input.application_stop = false;
    for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    { start[joint] = g_arm_task.control.applied_target_rad[joint]; }

    for (clock_ms = 4U; clock_ms <= 154U; ++clock_ms)
    {
        uint32_t elapsed = clock_ms - 4U;
        for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint) { reply(joint); }
        input.application_request_update = input.gripper_request_update = elapsed <= 30U && (elapsed % 10U) == 0U;
        if (input.application_request_update)
        {
            input.application_request_id = elapsed / 10U + 2U;
            input.application_timed_reference = true;
            input.application_trajectory_time_ms = elapsed;
            input.target_update_mask = 0x7FU;
            memcpy(input.joint_target_rad, start, sizeof(start));
            input.joint_target_rad[ARM_JOINT_PITCH2] += 0.0005f * (float)elapsed;
            input.joint_target_rad[ARM_JOINT_ROLL3] += 0.0005f * (float)elapsed;
            input.gripper_request = (ArmGripperRequest_t){
                .id = input.application_request_id, .action = ARM_GRIPPER_ROLL, .roll_update = true,
                .timed_roll = true, .roll_target_rad = input.joint_target_rad[ARM_JOINT_ROLL3]};
        }
        arm_task_control_step(&input, arm_task_snapshot_feedback());
        assert(g_arm_application.accepted && g_arm_application.timed_reference);
    }
    for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        held[joint] = g_arm_task.control.applied_target_rad[joint];
        sends[joint] = axis_motion[joint];
    }
    const float coordinate = g_arm_task.gripper.coordinate_target_rad;
    assert(fabsf(held[ARM_JOINT_PITCH2] - start[ARM_JOINT_PITCH2]) > 0.01f);
    /* 定时轨迹期间夹爪按实测腕角联动：本夹具的实测腕角不跟随参考，夹爪位置目标因此
     * 不随参考移动，而开度坐标 c=g-r 相对实测腕角保持不变。 */
    assert(fabsf(held[ARM_JOINT_GRIP] - start[ARM_JOINT_GRIP]) < 0.0001f);
    assert(fabsf(held[ARM_JOINT_GRIP] -
        (g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad + coordinate)) < 0.0001f);

    input.application_stop = input.application_request_update = input.gripper_request_update = true;
    input.application_timed_reference = false;
    input.application_request_id = 6U;
    input.target_update_mask = 0U;
    input.gripper_request = (ArmGripperRequest_t){.id = 6U, .action = ARM_GRIPPER_STOP};
    for (; clock_ms <= 162U; ++clock_ms)
    {
        for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint) { reply(joint); }
        arm_task_control_step(&input, arm_task_snapshot_feedback());
        input.application_request_update = input.gripper_request_update = false;
        assert(!g_arm_application.timed_reference && g_arm_application.completed);
        for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
        {
            assert(arm_task_axis_active(joint));
            assert(axis_motion[joint] > sends[joint]);
            if (joint == ARM_JOINT_GRIP)
            {
                /* 保持期夹爪按实测腕角保持开度坐标 c=g-r，不再冻结绝对位置目标。 */
                assert(fabsf(g_arm_task.control.applied_target_rad[ARM_JOINT_GRIP] -
                    (g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad + coordinate)) < 0.0001f);
                continue;
            }
            assert(fabsf(g_arm_task.control.applied_target_rad[joint] - held[joint]) < 0.0001f);
        }
    }

    /* 起点取已下发的保持角，即使负载导致实测角偏离也不释放位置环。 */
    input.application_stop = false;
    input.application_request_update = input.gripper_request_update = input.application_timed_reference = true;
    input.application_request_id = 7U;
    input.application_trajectory_time_ms = 0U;
    input.target_update_mask = 0x7FU;
    memcpy(input.joint_target_rad, held, sizeof(held));
    input.gripper_request = (ArmGripperRequest_t){.id = 7U, .action = ARM_GRIPPER_ROLL,
        .roll_update = true, .timed_roll = true, .roll_target_rad = held[ARM_JOINT_ROLL3]};
    assert(fabsf(g_arm_task.joint_feedback[ARM_JOINT_PITCH2].angle_rad - held[ARM_JOINT_PITCH2]) > 0.012f);
    /* 夹持物使夹爪实测角偏离保持目标；首帧仍须接续全部八轴的已下发目标。 */
    position_code[ARM_JOINT_GRIP] = (uint16_t)(position_code[ARM_JOINT_GRIP] + 1024U);
    reply(ARM_JOINT_GRIP);
    arm_task_control_step(&input, arm_task_snapshot_feedback());
    assert(fabsf(g_arm_task.joint_feedback[ARM_JOINT_GRIP].angle_rad - held[ARM_JOINT_GRIP]) > 0.10f);
    assert(g_arm_application.accepted && g_arm_application.timed_reference);
    for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        if (joint == ARM_JOINT_GRIP)
        {
            /* 首帧夹爪目标按实测腕角重算，偏移量等于 Roll3 的跟踪误差；开度坐标不变。 */
            assert(fabsf(g_arm_task.gripper.coordinate_target_rad - coordinate) < 0.0001f);
            assert(fabsf(g_arm_task.control.applied_target_rad[ARM_JOINT_GRIP] -
                (g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad + coordinate)) < 0.0001f);
            continue;
        }
        assert(fabsf(g_arm_task.control.applied_target_rad[joint] - held[joint]) < 0.0001f);
    }
}

/** @brief 运动与保持期间外力顶偏 Roll3，夹爪按实测腕角联动，开度坐标保持不变。 */
static void test_gripper_follows_measured_roll(void)
{
    ArmTaskCommand_t input = {.enabled = true, .application_control = true, .application_session = 1U,
        .application_lease_valid = true, .gripper_lease_valid = true, .tcp_epoch = 24U};
    float start[ARM_JOINT_COUNT];
    float roll_before = NAN;
    float coordinate = NAN;
    float roll_after;
    reset_fixture(0xFFU);
    activate();
    g_arm_task.gripper.view.homed = true;
    input.application_stop = input.application_request_update = input.gripper_request_update = true;
    input.application_request_id = 1U;
    input.gripper_request = (ArmGripperRequest_t){.id = 1U, .action = ARM_GRIPPER_STOP};
    clock_ms = 3U;
    arm_task_control_step(&input, arm_task_snapshot_feedback());
    assert(g_arm_application.completed);
    input.application_stop = false;
    for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    { start[joint] = g_arm_task.control.applied_target_rad[joint]; }

    /* 定时轨迹中顶偏 Roll3 实测角：夹爪目标同步偏移，开度坐标 c=g-r 不变。 */
    for (clock_ms = 4U; clock_ms <= 34U; ++clock_ms)
    {
        uint32_t elapsed = clock_ms - 4U;
        for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint) { reply(joint); }
        input.application_request_update = input.gripper_request_update = (elapsed % 10U) == 0U;
        if (input.application_request_update)
        {
            input.application_request_id = elapsed / 10U + 2U;
            input.application_timed_reference = true;
            input.application_trajectory_time_ms = elapsed;
            input.target_update_mask = 0x7FU;
            memcpy(input.joint_target_rad, start, sizeof(start));
            input.gripper_request = (ArmGripperRequest_t){
                .id = input.application_request_id, .action = ARM_GRIPPER_ROLL, .roll_update = true,
                .timed_roll = true, .roll_target_rad = input.joint_target_rad[ARM_JOINT_ROLL3]};
        }
        if (elapsed == 5U)
        {
            roll_before = g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad;
            coordinate = g_arm_task.gripper.coordinate_target_rad;
        }
        if (elapsed == 15U)
        { position_code[ARM_JOINT_ROLL3] = (uint16_t)(position_code[ARM_JOINT_ROLL3] + 120U); }
        arm_task_control_step(&input, arm_task_snapshot_feedback());
        assert(g_arm_application.accepted && g_arm_application.timed_reference);
    }
    roll_after = g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad;
    assert(fabsf(roll_after - roll_before) > 0.001f);
    assert(fabsf(g_arm_task.gripper.coordinate_target_rad - coordinate) < 0.0001f);
    assert(fabsf(g_arm_task.control.applied_target_rad[ARM_JOINT_GRIP] -
        (roll_after + coordinate)) < 0.0001f);
    /* Roll3 仍是绝对参考，不因实测偏离释放位置环。 */
    assert(fabsf(g_arm_task.control.applied_target_rad[ARM_JOINT_ROLL3] - start[ARM_JOINT_ROLL3]) < 0.0001f);

    input.application_stop = input.application_request_update = input.gripper_request_update = true;
    input.application_timed_reference = false;
    input.application_request_id = 6U;
    input.target_update_mask = 0U;
    input.gripper_request = (ArmGripperRequest_t){.id = 6U, .action = ARM_GRIPPER_STOP};
    for (clock_ms = 35U; clock_ms <= 40U; ++clock_ms)
    {
        for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint) { reply(joint); }
        arm_task_control_step(&input, arm_task_snapshot_feedback());
        input.application_request_update = input.gripper_request_update = false;
        assert(!g_arm_application.timed_reference && g_arm_application.completed);
    }

    /* 保持期再次顶偏 Roll3：同样保持开度坐标。 */
    position_code[ARM_JOINT_ROLL3] = (uint16_t)(position_code[ARM_JOINT_ROLL3] + 90U);
    for (clock_ms = 41U; clock_ms <= 43U; ++clock_ms)
    {
        for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint) { reply(joint); }
        arm_task_control_step(&input, arm_task_snapshot_feedback());
    }
    {
        const float roll_hold = g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad;
        assert(fabsf(roll_hold - roll_after) > 0.001f);
        assert(fabsf(g_arm_task.gripper.coordinate_target_rad - coordinate) < 0.0001f);
        assert(fabsf(g_arm_task.control.applied_target_rad[ARM_JOINT_GRIP] -
            (roll_hold + coordinate)) < 0.0001f);
        assert(fabsf(g_arm_task.control.applied_target_rad[ARM_JOINT_ROLL3] - start[ARM_JOINT_ROLL3]) < 0.0001f);
    }

    /* 腕角刚变、上一帧夹爪目标尚未更新时，新轨迹首帧仍继承原开合坐标。 */
    clock_ms = 44U;
    position_code[ARM_JOINT_ROLL3] = (uint16_t)(position_code[ARM_JOINT_ROLL3] + 100U);
    for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint) { reply(joint); }
    input.application_stop = false;
    input.application_request_update = input.gripper_request_update = input.application_timed_reference = true;
    input.application_request_id = 7U;
    input.application_trajectory_time_ms = 0U;
    input.target_update_mask = 0x7FU;
    memcpy(input.joint_target_rad, start, sizeof(start));
    input.gripper_request = (ArmGripperRequest_t){.id = 7U, .action = ARM_GRIPPER_ROLL,
        .roll_update = true, .timed_roll = true, .roll_target_rad = start[ARM_JOINT_ROLL3]};
    arm_task_control_step(&input, arm_task_snapshot_feedback());
    assert(g_arm_application.accepted && g_arm_application.timed_reference);
    assert(fabsf(g_arm_task.gripper.coordinate_target_rad - coordinate) < 0.0001f);
    assert(fabsf(g_arm_applied_grip_coordinate_rad - coordinate) < 0.0001f);

    /* 夹爪开度在两个定时点之间到达，H7 独立推进，腕速用完余量时暂停开合。 */
    input.application_request_update = input.gripper_request_update = false;
    input.host_load_id = 100U;
    input.host_load_epoch = input.tcp_epoch;
    input.host_opening = 0.65f;
    for (clock_ms = 45U; clock_ms <= 54U; ++clock_ms)
    {
        for (uint32_t joint = 0U; joint < ARM_JOINT_COUNT; ++joint) { reply(joint); }
        const uint32_t now = arm_task_snapshot_feedback();
        if (clock_ms == 45U) { input.host_load_stamp = HAL_GetTick(); }
        if (clock_ms >= 53U) { g_arm_task.joint_feedback[ARM_JOINT_ROLL3].velocity_rad_s = 0.5f; }
        const float previous = g_arm_task.gripper.coordinate_target_rad;
        arm_task_control_step(&input, now);
        assert(g_arm_application.timed_reference && g_arm_application.request_id == 7U);
        if (clock_ms < 53U) { assert(g_arm_task.gripper.coordinate_target_rad < previous); }
        else { assert(g_arm_task.gripper.coordinate_target_rad == previous); }
    }
}

/** @brief Per-axis normal motion cadence never throttles safety/zero; no catch-up bursts. */
static void test_motion_cadence(void)
{
    unsigned first[8], joint;
    ArmTaskCommand_t input={.enabled=true,.zero_request_mask=1U};
    reset_fixture(0xFFU);activate();
    for(joint=0U;joint<8U;++joint) { first[joint]=axis_motion[joint]; }
    g_arm_task.control.period_ms[0]=5U;
    g_arm_task.control.period_ms[1]=0U;
    step(true,false,3U);step(true,false,4U);step(true,false,6U);
    assert(axis_motion[0]==first[0] && axis_motion[1]==first[1]+3U);
    step(true,false,7U);
    assert(axis_motion[0]==first[0]+1U);
    /* Zero must still run on a non-motion tick. */
    clock_ms=8U;arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(zero_count[0]==1U && axis_motion[0]==first[0]+1U);
    step(false,false,9U);
    assert(g_arm_task.damiao_motor[0].Command.state==DM_ENABLE_DISABLED && axis_disable[0]>0U);
    step(true,false,10U);step(true,false,11U);
    assert(axis_motion[0]==first[0]+2U); /* First frame bypasses cadence after re-enable. */
    g_arm_motion_schedule[0].motion_time_ms=0xFFFFFFFEU;
    step(true,false,2U);assert(axis_motion[0]==first[0]+2U);
    step(true,false,3U);assert(axis_motion[0]==first[0]+3U);
    /* Fault checks also run on skipped ticks. */
    wire_state[0]=8U;reply(0U);step(true,false,4U);
    assert(FaultCode_Check(g_arm_task.motor_error[0]) == FAULT_CHECK_DRIVE_STATE);
}

/** @brief Admit tracking lag during a timed stream and retain genuine rejection codes across STOP. */
static void test_fault_code_and_stop_latch(void)
{
    ArmTaskCommand_t command = {0};
    ArmTaskSnapshot_t snapshot;
    FaultCode_t code;
    uint32_t axis;
    reset_fixture(0xFFU);
    activate();
    g_arm_task.gripper.view.homed = true;
    g_arm_application.completed = true;
    g_arm_task.joint_feedback[ARM_JOINT_PITCH2].angle_rad = 0.25f;
    command.target_update_mask = 0x7FU;
    for (axis = 0U; axis < ARM_JOINT_GRIP; ++axis)
    {
        command.joint_target_rad[axis] = g_arm_task.joint_feedback[axis].angle_rad;
        g_arm_task.control.applied_target_rad[axis] = command.joint_target_rad[axis];
    }

    /* 允许 Pitch1 的零点半码投影，拒绝真正不同的已保持目标。 */
    float held_pitch1 = command.joint_target_rad[ARM_JOINT_PITCH1];
    command.joint_target_rad[ARM_JOINT_PITCH1] = 0.0f;
    g_arm_task.control.applied_target_rad[ARM_JOINT_PITCH1] = -0.000190735f;
    assert(arm_task_check_timed_reference(&command) == FAULT_NONE);
    g_arm_task.control.applied_target_rad[ARM_JOINT_PITCH1] = -0.001f;
    code = arm_task_check_timed_reference(&command);
    assert(FaultCode_Object(code) == ARM_JOINT_PITCH1 &&
           FaultCode_Condition(code) == FAULT_CONDITION_MISMATCH);
    command.joint_target_rad[ARM_JOINT_PITCH1] = held_pitch1;
    g_arm_task.control.applied_target_rad[ARM_JOINT_PITCH1] = held_pitch1;

    command.joint_target_rad[ARM_JOINT_PITCH2] = -1.0f;
    code = arm_task_check_timed_reference(&command);
    assert(FaultCode_Module(code) == FAULT_MODULE_TRAJECTORY &&
           FaultCode_Phase(code) == FAULT_PHASE_START &&
           FaultCode_Object(code) == ARM_JOINT_PITCH2 &&
           FaultCode_Check(code) == FAULT_CHECK_POSITION &&
           FaultCode_Condition(code) == FAULT_CONDITION_BELOW);

    command.joint_target_rad[ARM_JOINT_PITCH2] = g_arm_task.joint_feedback[ARM_JOINT_PITCH2].angle_rad;
    command.application_velocity_rad_s[ARM_JOINT_PITCH2] = 10.0f;
    code = arm_task_check_timed_reference(&command);
    assert(FaultCode_Check(code) == FAULT_CHECK_VELOCITY && FaultCode_Object(code) == ARM_JOINT_PITCH2);

    command.application_velocity_rad_s[ARM_JOINT_PITCH2] = 0.0f;
    command.joint_target_rad[ARM_JOINT_PITCH2] += 0.07f;
    code = arm_task_check_timed_reference(&command);
    assert(FaultCode_Phase(code) == FAULT_PHASE_START &&
           FaultCode_Object(code) == ARM_JOINT_PITCH2 && FaultCode_Check(code) == FAULT_CHECK_CONTROL &&
           FaultCode_Condition(code) == FAULT_CONDITION_MISMATCH);

    /* A valid reference step may run even when joint and grip feedback both lag. */
    command.application_trajectory_time_ms = 20U;
    for (axis = 0U; axis < ARM_JOINT_GRIP; ++axis)
    { g_arm_application.reference_position[axis] = command.joint_target_rad[axis]; }
    g_arm_application.reference_position[ARM_JOINT_PITCH2] -= 0.005f;
    g_arm_task.gripper.goal_coordinate_rad = g_arm_task.joint_feedback[ARM_JOINT_GRIP].angle_rad -
                                             g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad;
    g_arm_task.joint_feedback[ARM_JOINT_GRIP].angle_rad += 0.12f;
    g_arm_application.timed_reference = true;
    command.application_trajectory_time_ms = 160U;
    assert(arm_task_check_timed_reference(&command) == FAULT_NONE);
    command.application_trajectory_time_ms = 20U;
    assert(arm_task_check_timed_reference(&command) == FAULT_NONE);

    command.joint_target_rad[ARM_JOINT_PITCH2] += 0.07f;
    code = arm_task_check_timed_reference(&command);
    assert(FaultCode_Phase(code) == FAULT_PHASE_RUN &&
           FaultCode_Object(code) == ARM_JOINT_PITCH2 && FaultCode_Check(code) == FAULT_CHECK_FOLLOW_STEP);

    command = (ArmTaskCommand_t){.application_control=true, .application_lease_valid=true,
        .application_session=7U, .enabled=true};
    g_arm_application.session = command.application_session;
    g_arm_application.request_id = 9U;
    g_arm_application.fault_code = code;
    arm_task_finish_cycle(&command, DWT_GetTimeMs());
    command.application_request_update = true;
    command.application_request_id = 10U;
    command.application_stop = true;
    bool recovery;
    (void)arm_task_update_application(&command, 4U, true, &recovery);
    arm_task_finish_cycle(&command, DWT_GetTimeMs());
    ArmTask_ReadSnapshot(&snapshot);
    assert(snapshot.application_request_id == 10U && snapshot.application_fault_request_id == 9U &&
           snapshot.application_fault == code);
}

/** @brief Send gravity-only Roll2 effort through the production J4310 codec at the eight held-out poses. */
static void test_roll2_sweep_gravity_direction(void)
{
    static const struct { float q[7]; float measured_nm; } poses[] = {
        {{0.007725f, 1.416476f, -0.002098f, 1.399443f, 2.080567f, -1.370260f, -6.285600f}, 0.121704f},
        {{0.007725f, 1.416492f, -0.002098f, 1.399443f, 1.031701f, -1.374456f, -6.285559f}, 0.160242f},
        {{0.007725f, 1.416486f, -0.002098f, 1.399443f, -2.082284f, -1.370070f, -6.284997f}, -0.100611f},
        {{0.007725f, 1.416474f, -0.002098f, 1.399443f, -1.036279f, -1.371977f, -6.284975f}, -0.079656f},
        {{0.007725f, 1.411651f, -0.002098f, 1.400587f, 2.090486f, 1.376936f, -6.285687f}, -0.122833f},
        {{0.007725f, 1.411651f, -0.002098f, 1.400587f, 1.040093f, 1.378271f, -6.285509f}, -0.031048f},
        {{0.007725f, 1.411651f, -0.002098f, 1.400587f, -2.091249f, 1.376554f, -6.285235f}, 0.113378f},
        {{0.007725f, 1.411651f, -0.002098f, 1.400587f, -1.042382f, 1.376936f, -6.285135f}, 0.041979f},
    };
    ArmTaskCommand_t input = {.enabled = true, .application_control = true, .application_lease_valid = true};
    float torque[ARM_GRAVITY_FITTED_AXES] = {0};

    reset_fixture(0xFFU);
    activate();
    g_arm_torque.mode = ARM_TORQUE_GRAVITY_ONLY;
    for (unsigned n = 0; n < sizeof(poses) / sizeof(poses[0]); ++n)
    {
        for (unsigned joint = 0; joint < ARM_GRAVITY_FITTED_AXES; ++joint)
        {
            g_arm_task.joint_feedback[joint].angle_rad = poses[n].q[joint];
        }
        for (unsigned step = 0; step < 26U; ++step)
        {
            arm_task_gravity_feedforward(&input, clock_ms, 0.010f, false, torque);
        }
        assert(arm_task_send_motion(ARM_JOINT_ROLL2, false, torque[ARM_JOINT_ROLL2]) == FAULT_NONE);
        const uint8_t *frame = last_motion[ARM_JOINT_ROLL2];
        unsigned code = ((unsigned)(frame[6] & 15U) << 8) | frame[7];
        const float torque_step = 25.0f / 4095.0f; /* Roll2 uses a signed 12.5 Nm mapping. */
        float wire_nm = -12.5f + (float)code * torque_step;
        assert(wire_nm * poses[n].measured_nm > 0.0f);
        assert(fabsf(wire_nm - torque[ARM_JOINT_ROLL2]) <= torque_step);
    }
}

/** @brief Model-derived bounds enclose the output, including previously clipped Roll1 poses. */
static void test_gravity_outside_sampled_angles(void)
{
    ArmTaskCommand_t input = {.enabled = true, .application_control = true, .application_lease_valid = true};
    float angles[ARM_GRAVITY_FITTED_AXES] = {0.0f, 0.90f, 1.20f, 0.80f, 0.0f, 0.0f, 0.0f};
    const float model_limits[ARM_GRAVITY_FITTED_AXES] = {0.0f, 22.0f, 6.7f, 6.2f, 0.6f, 0.5f, 0.1f};
    const float roll1_negative_pose[ARM_GRAVITY_FITTED_AXES] =
        {-0.00715f, 0.392f, -0.38243f, 0.529f, -0.18406f, 0.008f, 0.128f};
    const float roll1_positive_pose[ARM_GRAVITY_FITTED_AXES] =
        {-0.00715f, 0.392f, 0.49001f, 0.530f, 0.06352f, 0.007f, -0.072f};
    const float pitch1_holdout_pose[ARM_GRAVITY_FITTED_AXES] =
        {0.012f, 2.133f, 0.035f, 2.250f, 0.15f, -0.008f, 0.01f};
    const float pitch2_holdout_pose[ARM_GRAVITY_FITTED_AXES] =
        {0.012f, 0.392f, 0.035f, 2.353f, 0.15f, -0.003f, 0.01f};
    const float pitch3_holdout_pose[ARM_GRAVITY_FITTED_AXES] =
        {0.012f, 0.390f, 0.035f, 0.530f, 0.15f, 1.309f, 0.01f};
    float limits[ARM_GRAVITY_FITTED_AXES];
    float expected[ARM_GRAVITY_FITTED_AXES];
    float torque[ARM_GRAVITY_FITTED_AXES] = {0.0f};
    unsigned joint;
    unsigned step_index;

    reset_fixture(0xFFU);
    activate();
    g_arm_task.gripper.view.homed = false;
    g_arm_task.gripper.view.opening = NAN;
    assert(!ArmGravityCompensation_CalculateFittedLimits(NULL));
    assert(ArmGravityCompensation_CalculateFittedLimits(limits));
    /* Low-angle plateau, taper midpoint and outside-band regression. */
    {
        const float pose[7] = {0.0f, 0.610865238f, 0.0f, 2.094395102f, 0.0f, 0.0f, 0.0f};
        assert(ArmGravityCompensation_CalculateFitted(pose, expected));
        assert(fabsf(expected[ARM_JOINT_PITCH1] - (13.3572721f)) < 0.0001f);
    }
    {
        const float pose[7] = {0.0f, 0.785398163f, 0.0f, 2.094395102f, 0.0f, 0.0f, 0.0f};
        assert(ArmGravityCompensation_CalculateFitted(pose, expected));
        assert(fabsf(expected[ARM_JOINT_PITCH1] - (10.3498022f)) < 0.0001f);
    }
    {
        const float pose[7] = {0.0f, 0.959931089f, 0.0f, 2.094395102f, 0.0f, 0.0f, 0.0f};
        assert(ArmGravityCompensation_CalculateFitted(pose, expected));
        assert(fabsf(expected[ARM_JOINT_PITCH1] - (7.0345069f)) < 0.0001f);
    }
    /* Replay two opposite Roll1 poses and verify coupled torques from the refitted table. */
    assert(ArmGravityCompensation_CalculateFitted(roll1_negative_pose, expected));
    assert(fabsf(expected[ARM_JOINT_ROLL1] - 1.28235f) < 0.0001f);
    assert(fabsf(expected[ARM_JOINT_ROLL2] - 0.02155f) < 0.0001f);
    assert(fabsf(expected[ARM_JOINT_ROLL3] - 0.02401f) < 0.0001f);
    assert(fabsf(expected[ARM_JOINT_PITCH1] - 8.96631f) < 0.0001f);
    assert(ArmGravityCompensation_CalculateFitted(roll1_positive_pose, expected));
    assert(fabsf(expected[ARM_JOINT_ROLL1] + 1.71293f) < 0.0001f);
    assert(fabsf(expected[ARM_JOINT_ROLL2] + 0.07213f) < 0.0001f);
    assert(fabsf(expected[ARM_JOINT_ROLL3] - 0.05023f) < 0.0001f);
    assert(fabsf(expected[ARM_JOINT_PITCH1] - 9.08731f) < 0.0001f);
    /* Check each large-angle Pitch branch against the identification model. */
    assert(ArmGravityCompensation_CalculateFitted(pitch1_holdout_pose, expected));
    assert(fabsf(expected[ARM_JOINT_PITCH1] + 14.00249f) < 0.0001f);
    assert(ArmGravityCompensation_CalculateFitted(pitch2_holdout_pose, expected));
    assert(fabsf(expected[ARM_JOINT_PITCH2] + 3.37762f) < 0.0001f);
    assert(ArmGravityCompensation_CalculateFitted(pitch3_holdout_pose, expected));
    assert(fabsf(expected[ARM_JOINT_PITCH3] - 0.27187f) < 0.0001f);
    for (joint = 0U; joint < ARM_GRAVITY_FITTED_AXES; ++joint)
    {
        assert(fabsf(limits[joint] - model_limits[joint]) < 0.00001f);
        g_arm_task.joint_feedback[joint].angle_rad = angles[joint];
    }
    assert(ArmGravityCompensation_CalculateFitted(angles, expected));
    assert(fabsf(expected[ARM_JOINT_ROLL1]) > 0.60f);
    for (step_index = 1U; step_index <= 30U; ++step_index)
    {
        const float fraction = fminf(1.0f, (float)step_index / 25.0f);
        arm_task_gravity_feedforward(&input, clock_ms, 0.010f, false, torque);
        for (joint = 0U; joint < ARM_GRAVITY_FITTED_AXES; ++joint)
        {
            assert(fabsf(torque[joint] - fraction * expected[joint]) < 0.00001f);
        }
    }

    /* A disable clears the feedforward and restarts the ramp on the next enable. */
    input.enabled = false;
    memset(torque, 0, sizeof(torque));
    arm_task_gravity_feedforward(&input, clock_ms, 0.001f, false, torque);
    for (joint = 0U; joint < ARM_GRAVITY_FITTED_AXES; ++joint) { assert(torque[joint] == 0.0f); }
    input.enabled = true;
    arm_task_gravity_feedforward(&input, clock_ms, 0.010f, false, torque);
    assert(fabsf(torque[ARM_JOINT_PITCH1] - 0.04f * expected[ARM_JOINT_PITCH1]) < 0.00001f);
    input.application_lease_valid = false;
    input.hand_guiding = true;
    g_arm_task.gripper.view.homed = true;
    g_arm_task.gripper.view.opening = 0.9f;
    arm_task_gravity_feedforward(&input, clock_ms, 0.010f, false, torque);
    assert(fabsf(torque[ARM_JOINT_PITCH1] - 0.08f * expected[ARM_JOINT_PITCH1]) < 0.00001f);
}

/** @brief Re-enable holds the measured opening after both disabled motors were moved. */
static void test_gripper_hold_after_disable(void)
{
    reset_fixture(0xFFU);
    activate();
    ArmGripper_t *gripper = &g_arm_task.gripper;
    gripper->view.homed = true;
    gripper->view.active = true;
    gripper->view.closed_coordinate_rad = 1.0f;
    gripper->coordinate_target_rad = -4.0f;
    const unsigned grip_frames = axis_motion[ARM_JOINT_GRIP];
    step(false, false, 3U);
    position_code[ARM_JOINT_ROLL3] += 160U;
    position_code[ARM_JOINT_GRIP] += 300U;
    step(false, false, 4U);
    assert(gripper->view.homed && !gripper->view.active && axis_motion[ARM_JOINT_GRIP] == grip_frames);
    const float roll = g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad;
    const float drive = g_arm_task.joint_feedback[ARM_JOINT_GRIP].angle_rad;
    step(true, false, 5U);
    step(true, false, 6U);
    step(true, false, 7U);
    assert(gripper->view.active && gripper->view.phase == ARM_GRIPPER_DONE);
    assert(gripper->view.closed_coordinate_rad == 1.0f);
    assert(fabsf(gripper->coordinate_target_rad - (drive - roll)) < 0.00001f);
    assert(fabsf(g_arm_task.control.applied_target_rad[ARM_JOINT_GRIP] - drive) < 0.00001f);

    position_code[ARM_JOINT_ROLL3] += 90U;
    step(true, false, 8U);
    const float moved_roll = g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad;
    assert(fabsf(moved_roll - roll) > 0.001f);
    assert(fabsf(g_arm_task.control.applied_target_rad[ARM_JOINT_ROLL3] - roll) < 0.00001f);
    assert(fabsf(g_arm_task.control.applied_target_rad[ARM_JOINT_GRIP] -
                 (drive - roll + moved_roll)) < 0.00001f);
}

/** @brief Production RC entry, motor feedback, settle, command takeover and disable. */
static void test_hand_guiding(void)
{
    const ArmJoint_e joint = ARM_JOINT_PITCH2;
    ArmTaskCommand_t command;
    float held = NAN;
    float captured = NAN;
    float kp;
    float roll_start;
    float coordinate;

    reset_fixture(0xFFU);
    activate();
    kp = g_arm_task.control.joint_pid[joint].kp;
    roll_start = g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad;
    coordinate = g_arm_task.joint_feedback[ARM_JOINT_GRIP].angle_rad - roll_start;
    g_arm_task.gripper.view.homed = true;
    ArmGripper_CancelMotion(&g_arm_task.gripper, FAULT_NONE);
    remote_ctrl.rc.s[REMOTE_SWITCH_SW1] = RC_SW_DOWN;
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_MID;
    input_iw_edges = RC_IW_EDGE_ENTER_UP;
    input_cycle();
    assert(!g_arm_input.hand_guiding);
    input_iw_edges = 0U;
    input_edges = RC_SWITCH_EDGE_TO_UP;
    input_cycle();
    assert(g_arm_input.enabled && !g_arm_input.hand_guiding);
    input_edges = 0U;
    input_iw_edges = RC_IW_EDGE_ENTER_DOWN;
    input_cycle();
    assert(g_arm_input.hand_guiding);
    input_iw_edges = 0U;
    arm_task_read_command(&command);

    for (clock_ms = 3U; clock_ms <= 24U; ++clock_ms)
    {
        unsigned axis;
        /* Pitch2 reports about 0.190 and 0.200 rad/s on either side of the threshold. */
        if (clock_ms == 4U)
        {
            position_code[joint] += 12U;
            pitch2_velocity_code = 0x813U;
        }
        if (clock_ms == 5U) { pitch2_velocity_code = 0x814U; }
        if (clock_ms == 8U)
        {
            pitch2_velocity_code = 0x813U;
            position_code[joint] += 3U;
        }
        if (clock_ms == 9U) { position_code[joint] += 20U; }
        if (clock_ms == 10U)
        {
            /* 腕部尚未达到跟随速度，两电机同步偏移时实测开度不变。 */
            position_code[ARM_JOINT_ROLL3] += 100U;
            position_code[ARM_JOINT_GRIP] += 50U;
        }
        if (clock_ms == 12U)
        {
            position_code[ARM_JOINT_ROLL3] += 10U;
            roll3_velocity_code = 0x860U;
        }
        if (clock_ms == 14U) { roll3_velocity_code = 0x800U; }
        for (axis = 0U; axis < ARM_JOINT_COUNT; ++axis) { reply(axis); }
        arm_task_control_step(&command, arm_task_snapshot_feedback());
        float target = g_arm_task.control.joint_target_rad[joint];
        if (clock_ms == 3U) { held = target; }
        if (clock_ms == 4U) { assert(target == held); }
        if (clock_ms == 5U)
        {
            assert(g_arm_hand_guiding.joint[joint].moving);
            assert(fabsf(fabsf(target - held) - 0.001f) < 0.00001f);
        }
        if (clock_ms == 8U)
        {
            captured = g_arm_task.joint_feedback[joint].angle_rad;
        }
        if (clock_ms >= 8U)
        {
            assert(!g_arm_hand_guiding.joint[joint].moving);
            assert(g_arm_hand_guiding.joint[joint].goal_rad == captured);
        }
        assert(g_arm_task.control.joint_pid[joint].kp == kp);
        assert(g_arm_task.gripper.view.active);
        assert(fabsf(g_arm_task.control.joint_target_rad[ARM_JOINT_GRIP] -
                     g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad - coordinate) < 0.00001f);
        if (clock_ms == 10U)
        {
            assert(!g_arm_hand_guiding.joint[ARM_JOINT_ROLL3].moving);
            assert(fabsf(g_arm_task.control.applied_target_rad[ARM_JOINT_ROLL3] - roll_start) < 0.00001f);
            unsigned roll_code = ((unsigned)(last_motion[ARM_JOINT_ROLL3][6] & 0x0FU) << 8U) |
                last_motion[ARM_JOINT_ROLL3][7];
            unsigned grip_code = ((unsigned)(last_motion[ARM_JOINT_GRIP][6] & 0x0FU) << 8U) |
                last_motion[ARM_JOINT_GRIP][7];
            float roll_torque = ((float)roll_code / 4095.0f * 2.0f - 1.0f) * RS05_MOTOR_TORQUE_MAX;
            float grip_torque = ((float)grip_code / 4095.0f * 2.0f - 1.0f) * RS05_MOTOR_TORQUE_MAX;
            assert(fabsf(fabsf(roll_torque) * 2.0f - 0.60f) < 0.006f);
            assert(fabsf(grip_torque) < 0.01f);
        }
    }
    assert(fabsf(g_arm_task.control.joint_target_rad[joint] - captured) < 0.00001f);
    assert(fabsf(g_arm_task.control.joint_target_rad[ARM_JOINT_ROLL3] - roll_start) > 0.001f);
    input_cycle();
    assert(g_arm_input.hand_guiding);
#if ARM_INPUT_SOURCE == ARM_INPUT_SOURCE_DEBUG_LINK
    assert(submit_parameter(ARM_JOINT_YAW, DEBUG_LINK_ARM_TARGET_RAD, 0.1f));
#else
    usb_control(ARM_USB_CONTROL_STOP, 1U, 10U, 0U);
#endif
    input_cycle();
    assert(!g_arm_input.hand_guiding);

    input_iw_edges = RC_IW_EDGE_ENTER_UP;
    input_cycle();
    assert(g_arm_input.hand_guiding);
    input_iw_edges = 0U;
    input_ready = false;
    input_cycle();
    assert(!g_arm_input.hand_guiding && g_arm_input.freeze_targets);
    input_ready = true;
    input_cycle();
    assert(!g_arm_input.hand_guiding);

    input_iw_edges = RC_IW_EDGE_ENTER_UP;
    input_cycle();
    assert(g_arm_input.hand_guiding);
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_DOWN;
    input_edges = RC_SWITCH_EDGE_TO_DOWN;
    input_cycle();
    arm_task_read_command(&command);
    assert(!command.hand_guiding && !command.enabled);
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(axis_disable[joint] > 0U && !g_arm_hand_guiding.active);
}

/** @brief 遥控夹爪 HOME 单独启动，切换手臂模式不打断，失能后停止。 */
static void test_local_home(void)
{
    ArmTaskCommand_t command;
    reset_fixture(0xFFU);
    activate();
    g_arm_task.control.motion_limit_enabled = false;
    remote_ctrl.rc.s[REMOTE_SWITCH_SW1] = RC_SW_MID;
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_MID;
    input_edges = RC_SWITCH_EDGE_TO_UP;
    input_cycle();
    input_edges = 0U;
    input_iw_edges = RC_IW_EDGE_ENTER_UP;
    input_cycle();
    assert(g_arm_input.enabled && g_arm_input.local_pose == ARM_LOCAL_POSE_NONE &&
           g_arm_input.gripper_home_start && !g_arm_input.local_pose_start && !g_arm_input.hand_guiding);
    input_iw_edges = RC_IW_EDGE_LEAVE_UP;
    input_cycle();
    assert(g_arm_input.local_pose == ARM_LOCAL_POSE_NONE);
    input_iw_edges = 0U;
    arm_task_read_command(&command);

    float pitch_start = g_arm_task.control.applied_target_rad[ARM_JOINT_PITCH1];
    for (clock_ms = 3U; clock_ms <= 630U; ++clock_ms)
    {
        for (unsigned joint = 0U; joint < ARM_JOINT_COUNT; ++joint) { reply(joint); }
        arm_task_control_step(&command, arm_task_snapshot_feedback());
        command.gripper_home_start = false;
        assert(!g_arm_local_pose.running && g_arm_task.gripper.view.phase == ARM_GRIPPER_SEEKING);
        assert(g_arm_task.gripper.speed_rad_s == g_arm_task.gripper.home_speed_rad_s);
        assert(g_arm_task.gripper.acceleration_rad_s2 == g_arm_task.gripper.home_acceleration_rad_s2);
        assert(fabsf(g_arm_task.control.applied_target_rad[ARM_JOINT_PITCH1] - pitch_start) < 0.001f);
    }
    remote_ctrl.rc.s[REMOTE_SWITCH_SW1] = RC_SW_DOWN;
    input_iw_edges = RC_IW_EDGE_ENTER_UP;
    input_cycle();
    arm_task_read_command(&command);
    assert(command.local_pose == ARM_LOCAL_POSE_NONE && command.hand_guiding);
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(g_arm_local_gripper_home && g_arm_task.gripper.view.phase == ARM_GRIPPER_SEEKING);
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_DOWN;
    input_edges = RC_SWITCH_EDGE_TO_DOWN;
    input_cycle();
    arm_task_read_command(&command);
    assert(command.local_pose == ARM_LOCAL_POSE_NONE && !command.enabled);
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(!g_arm_local_pose.running && !g_arm_task.gripper.home_sequence);
    assert(axis_disable[ARM_JOINT_ROLL3] > 0U && axis_disable[ARM_JOINT_GRIP] > 0U);

    /* 摆姿态单独使用摆姿态表时可回 Roll3，夹爪不会开始寻零。 */
    reset_fixture(0xFFU);
    activate();
    g_arm_task.control.motion_limit_enabled = false;
    command = (ArmTaskCommand_t){.enabled = true, .local_pose = ARM_LOCAL_POSE_INITIAL,
        .local_pose_start = true};
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(g_arm_task.gripper.action == ARM_GRIPPER_ROLL);
    assert(g_arm_task.gripper.goal_roll_rad == 0.0f);
    assert(!g_arm_task.gripper.home_sequence && !g_arm_local_gripper_home);
    assert(g_arm_task.gripper.view.request_id == 0U);
    g_arm_task.control.motion_limit_enabled = true;
    g_arm_task.control.motion_limit[ARM_JOINT_PITCH1].speed_rad_s = 0.3f;
    command.local_pose_start = false;
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(!g_arm_local_pose.running);
}

/** @brief 只有新下边缘启动零点动作，接管时维持既有运控。 */
static void test_remote_pose_action(void)
{
    const ArmJoint_e pitch = ARM_JOINT_PITCH1;
    ArmTaskCommand_t command;
    reset_fixture(0xFFU);
    activate();
    remote_ctrl.rc.s[REMOTE_SWITCH_SW1] = RC_SW_DOWN;
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_UP;
    input_edges = RC_SWITCH_EDGE_TO_UP;
    input_iw_edges = RC_IW_EDGE_ENTER_DOWN;
    input_cycle();
    assert(g_arm_input.enabled && g_arm_input.local_pose == ARM_LOCAL_POSE_NONE);
    input_edges = 0U;
    input_iw_edges = RC_IW_EDGE_ENTER_UP | RC_IW_EDGE_LEAVE_DOWN;
    input_cycle();
    assert(g_arm_input.local_pose == ARM_LOCAL_POSE_NONE);

    /* 在已有位置支撑和腕部动作未结束时，用新姿态接管。 */
    command = (ArmTaskCommand_t){.enabled = true, .gripper_lease_valid = true,
        .target_update_mask = (uint8_t)(1U << pitch), .gripper_request_update = true,
        .gripper_request = {.id = 1U, .action = ARM_GRIPPER_ROLL, .roll_update = true,
            .roll_target_rad = 0.7f, .speed_rad_s = 1.0f, .acceleration_rad_s2 = 2.0f}};
    command.joint_target_rad[pitch] = 0.25f;
    for (clock_ms = 3U; clock_ms < 24U; ++clock_ms)
    {
        for (unsigned joint = 0U; joint < ARM_JOINT_COUNT; ++joint) { reply(joint); }
        arm_task_control_step(&command, arm_task_snapshot_feedback());
        command.gripper_request_update = false;
        command.target_update_mask = 0U;
    }
    const float applied = g_arm_task.control.applied_target_rad[pitch];
    const float roll_previous = g_arm_task.gripper.view.roll_target_rad;
    const float roll_speed = g_arm_task.gripper.roll_velocity_rad_s;
    assert(fabsf(applied - g_arm_task.joint_feedback[pitch].angle_rad) > 0.05f);
    assert(roll_speed > 0.01f && g_arm_task.gripper.view.phase == ARM_GRIPPER_MOVING);
    const unsigned disabled = disable_count;

    input_iw_edges = RC_IW_EDGE_ENTER_DOWN;
    input_cycle();
    input_iw_edges = 0U;
    input_cycle(); /* 普通遥控续帧不能吞掉尚未消费的动作边沿。 */
    arm_task_read_command(&command);
    assert(command.local_pose == ARM_LOCAL_POSE_INITIAL && command.local_pose_start);
    assert(!command.gripper_home_start);
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(g_arm_local_pose.running && disable_count == disabled);
    assert(fabsf(g_arm_task.control.applied_target_rad[pitch] - applied) < 0.001f);
    assert(g_arm_task.gripper.goal_roll_rad == 0.0f);
    assert(g_arm_task.gripper.view.roll_target_rad > roll_previous);
    assert(fabsf(g_arm_task.gripper.roll_velocity_rad_s - roll_speed) <= 0.00201f);

    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_DOWN;
    input_edges = RC_SWITCH_EDGE_TO_DOWN;
    input_cycle();
    arm_task_read_command(&command);
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(!g_arm_local_pose.running && disable_count > disabled);

    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_UP;
    input_edges = RC_SWITCH_EDGE_TO_UP;
    input_cycle();
    arm_task_read_command(&command);
    assert(command.enabled && command.local_pose == ARM_LOCAL_POSE_NONE && !command.local_pose_start);
    /* ArmTask 给重新使能的电机发送实测保持，旧角度选择也不能重启。 */
    command.local_pose = ARM_LOCAL_POSE_INITIAL;
    for (++clock_ms; clock_ms < 42U; ++clock_ms)
    {
        for (unsigned joint = 0U; joint < ARM_JOINT_COUNT; ++joint) { reply(joint); }
        arm_task_control_step(&command, arm_task_snapshot_feedback());
        assert(!g_arm_local_pose.running);
    }
    assert(fabsf(g_arm_task.control.applied_target_rad[pitch] -
                 g_arm_task.joint_feedback[pitch].angle_rad) < 0.001f);
}

/** @brief CH1 按比例累加开度，回中保持，失能后先回中再接受非零输入。 */
static void test_remote_gripper_stick(void)
{
    ArmTaskCommand_t command;
    reset_fixture(0xFFU);
    activate();
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_UP;
    remote_ctrl.rc.ch[1] = RC_CH_VALUE_MAX;
    input_edges = RC_SWITCH_EDGE_TO_UP;
    input_cycle();
    assert(g_arm_input.gripper_stick == 0.0f);
    input_edges = 0U;
    remote_ctrl.rc.ch[1] = 0;
    input_cycle();
    remote_ctrl.rc.ch[1] = RC_CH_VALUE_MAX;
    input_cycle();
    arm_task_read_command(&command);
    assert(command.gripper_stick == 1.0f);
    clock_ms = 3U;
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(!g_arm_task.gripper.view.active); /* 未标定时不解释绝对开度。 */

    ArmGripper_t *gripper = &g_arm_task.gripper;
    float roll = g_arm_task.joint_feedback[ARM_JOINT_ROLL3].angle_rad;
    float coordinate = g_arm_task.joint_feedback[ARM_JOINT_GRIP].angle_rad - roll;
    gripper->view.homed = true;
    gripper->view.closed_coordinate_rad = coordinate - 0.5f * gripper->travel_rad;
    for (clock_ms = 4U; clock_ms <= 7U; ++clock_ms)
    {
        /* 先满杆开，再半杆关，最后回中。夹爪角速度安全上限由 fixture 设为 0.5 rad/s。 */
        if (clock_ms == 6U) { remote_ctrl.rc.ch[1] = -RC_CH_VALUE_MAX / 2; }
        if (clock_ms == 7U) { remote_ctrl.rc.ch[1] = 0; }
        input_cycle();
        arm_task_read_command(&command);
        arm_task_control_step(&command, arm_task_snapshot_feedback());
        float expected = coordinate - (clock_ms == 4U ? 0.0005f :
                                      clock_ms == 5U ? 0.0010f : 0.00075f);
        assert(fabsf(gripper->goal_coordinate_rad - expected) < 0.00001f);
        assert(fabsf(gripper->goal_roll_rad - roll) < 0.00001f);
    }
    assert(g_arm_remote_gripper && gripper->view.active);

    command.gripper_home_start = true;
    command.gripper_stick = 1.0f;
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(gripper->home_sequence && !g_arm_remote_gripper);
}

/** @brief Encoder direction, acceleration, braking, wrap, invalid data and travel boundaries. */
static void test_hand_assist_model(void)
{
    ArmHandAssist_t a = {0};
    float angle = 1.0f;
    uint32_t stamp = UINT32_MAX - 25U;
    for (unsigned int i = 0U; i < 10U; ++i)
    {
        ArmDynamics_UpdateHandAssist(&a, 1U, stamp, angle, 0.10f, 0.0f, 3.0f);
        assert(a.friction_nm == 0.0f && a.inertia_nm == 0.0f);
        stamp += 12U;
    }
    for (unsigned int i = 0U; i < 10U; ++i)
    {
        float speed = 0.20f + 0.01f * (float)i;
        angle += speed * 0.012f;
        ArmDynamics_UpdateHandAssist(&a, 1U, stamp, angle, speed, 0.0f, 3.0f);
        assert(a.friction_nm > 0.0f && a.friction_nm <= 0.35f * 0.844f);
        if (i == 0U) { assert(a.inertia_nm == 0.0f); }
        else { assert(a.inertia_nm > 0.0f && a.inertia_nm <= 0.25f * 1.238f * 0.30f); }
        stamp += 12U;
    }
    angle += 0.12f * 0.012f;
    ArmDynamics_UpdateHandAssist(&a, 1U, stamp, angle, 0.12f, 0.0f, 3.0f);
    assert(a.friction_nm > 0.0f && a.inertia_nm < 0.0f);
    ArmDynamics_UpdateHandAssist(&a, 1U, stamp + 1U, angle, -0.20f, 0.0f, 3.0f);
    assert(a.friction_nm == 0.0f && a.inertia_nm == 0.0f);
    angle -= 0.20f * 0.012f;
    ArmDynamics_UpdateHandAssist(&a, 1U, stamp + 13U, angle, -0.20f, 0.0f, 3.0f);
    assert(a.friction_nm < 0.0f && a.inertia_nm == 0.0f);
    ArmDynamics_UpdateHandAssist(&a, 1U, stamp + 50U, angle, -0.20f, 0.0f, 3.0f);
    assert(a.friction_nm == 0.0f && a.inertia_nm == 0.0f);
    ArmDynamics_UpdateHandAssist(&a, 1U, stamp + 62U, NAN, -0.20f, 0.0f, 3.0f);
    assert(!a.initialized);
    for (unsigned int axis = 0U; axis < 7U; ++axis)
    {
        a = (ArmHandAssist_t){0};
        ArmDynamics_UpdateHandAssist(&a, axis, 0U, 0.90f, 1.2f, -1.0f, 1.0f);
        ArmDynamics_UpdateHandAssist(&a, axis, 12U, 0.92f, 1.2f, -1.0f, 1.0f);
        assert(a.friction_nm > 0.0f);
        ArmDynamics_UpdateHandAssist(&a, axis, 24U, 1.0f, 1.5f, -1.0f, 1.0f);
        assert(a.friction_nm == 0.0f && a.inertia_nm == 0.0f);
    }
}

/** @brief Verify commanded source contributions with local control, hand-guiding and the observer. */
static void test_measured_motion_output(void)
{
    const unsigned int pitch = ARM_JOINT_PITCH2;
    for (unsigned int path = 0U; path < 8U; ++path)
    {
        bool external = path == 2U || path >= 5U;
        bool custom = external && path != 7U;
        unsigned int mask = path == 5U ? ARM_SOURCE_FRICTION : (path == 6U ? ARM_SOURCE_INERTIA : 14U);
        ArmTaskCommand_t input = {.enabled = true, .application_control = (path >= 2U),
            .application_lease_valid = external, .application_session = (external ? 1U : 0U),
            .application_request_update = external, .application_stop = true,
            .torque_mode_update = custom, .torque_mode = (ArmTorqueMode_e)(16U + mask),
            .hand_guiding = (path == 1U), .local_pose = (path == 4U ? ARM_LOCAL_POSE_INITIAL : ARM_LOCAL_POSE_NONE),
            .local_pose_start = (path == 4U), .application_request_id = 1U};
        reset_fixture(0xFFU);
        position_code[pitch] = 30000U;
        activate();
        bool saw_inertia = false;
        for (clock_ms = 3U; clock_ms < 65U; ++clock_ms)
        {
            position_code[pitch] = (uint16_t)(position_code[pitch] - (clock_ms < 32U ? 1U : 2U));
            pitch2_velocity_code = (uint16_t)(clock_ms < 32U ? 0x7e0U : 0x7c0U);
            for (unsigned int j = 0U; j < ARM_JOINT_COUNT; ++j) { reply(j); }
            arm_task_control_step(&input, arm_task_snapshot_feedback());
            input.application_request_update = false;
            input.local_pose_start = false;
            saw_inertia = saw_inertia || g_arm_torque.inertia[pitch] > 0.0f;
        }
        assert(g_arm_manual.active && !g_arm_application.timed_reference);
        assert(saw_inertia == (path != 5U));
        assert((g_arm_torque.friction[pitch] > 0.0f) == (path != 6U));
        if (custom) { assert(g_arm_torque.closed[pitch] == 0.0f); }
        if (external) { input.application_lease_valid = false; }
        else { input.freeze_targets = true; }
        arm_task_control_step(&input, arm_task_snapshot_feedback());
        assert(!g_arm_manual.active && g_arm_torque.friction[pitch] == 0.0f && g_arm_torque.inertia[pitch] == 0.0f);
        if (external)
        {
            /* A USB reset after lease loss is distinct from a board that booted without a host. */
            input.application_session = 0U;
            ++clock_ms;
            arm_task_control_step(&input, arm_task_snapshot_feedback());
            assert(!g_arm_manual.active);
        }
    }
}

/** @brief Exercise every source mask through the production DM and coupled RS05 send paths. */
static void test_dynamics_sources(void)
{
    float velocity[7] = {0.0f, 0.12f, -0.12f, 0.16f, 0.1f, 0.2f, -0.2f};
    float prior[7] = {0.0f};
    reset_fixture(0xFFU);
    activate();
    ArmDynamics_Friction(velocity, g_arm_application.friction_nm);
    ArmDynamics_Inertia(velocity, prior, 0.0f, g_arm_application.inertia_nm);
    for (unsigned int j = 0U; j < 7U; ++j) { assert(g_arm_application.inertia_nm[j] == 0.0f); }
    ArmDynamics_Inertia(velocity, prior, 0.020f, g_arm_application.inertia_nm);
    assert(fabsf(g_arm_application.inertia_nm[1] - 1.238f * 0.300f) < 0.0001f);
    assert(g_arm_application.inertia_nm[2] < 0.0f && g_arm_application.inertia_nm[6] == 0.0f);
    g_arm_application.timed_reference = true;
    memcpy(g_arm_application.reference_velocity, velocity, sizeof(velocity));
    for (unsigned int mask = 0U; mask < 16U; ++mask)
    {
        g_arm_torque.mode = (ArmTorqueMode_e)(16U + mask);
        assert(arm_task_torque_sources(g_arm_torque.mode) == mask);
        for (unsigned int j = 0U; j < ARM_JOINT_COUNT; ++j)
        {
            assert(arm_task_send_motion(j, false, 0.20f) == FAULT_NONE);
            if ((mask & ARM_SOURCE_PD) == 0U) { assert(g_arm_torque.closed[j] == 0.0f); }
            if ((mask & ARM_SOURCE_GRAVITY) == 0U) { assert(g_arm_torque.gravity[j] == 0.0f); }
            if ((mask & ARM_SOURCE_FRICTION) == 0U) { assert(g_arm_torque.friction[j] == 0.0f); }
            if ((mask & ARM_SOURCE_INERTIA) == 0U) { assert(g_arm_torque.inertia[j] == 0.0f); }
        }
        assert(fabsf(g_arm_torque.friction[6]-g_arm_torque.friction[7]) < 0.00001f);
        assert((g_arm_torque.friction[1] > 0.8f) == ((mask & ARM_SOURCE_FRICTION) != 0U));
        assert((g_arm_torque.inertia[1] > 0.3f) == ((mask & ARM_SOURCE_INERTIA) != 0U));
    }
    g_arm_application.timed_reference = false;
    assert(arm_task_send_motion(1U, false, 0.20f) == FAULT_NONE);
    assert(g_arm_torque.inertia[1] == 0.0f && g_arm_torque.friction[1] == 0.0f);
}

/** @brief Explicit test modes change the transmitted controller and snap back on lease loss. */
static void test_torque_observation_modes(void)
{
    ArmTaskCommand_t command = {
        .enabled = true, .application_control = true, .application_lease_valid = true,
        .application_session = 1U, .application_request_update = true,
        .application_request_id = 1U, .application_stop = true, .torque_mode_update = true,
        .torque_mode = ARM_TORQUE_CLOSED_LOOP,
    };
    reset_fixture(0xFFU);
    activate();
    const float gain = g_arm_task.control.joint_pid[ARM_JOINT_PITCH1].kp;
    clock_ms = 3U;
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(g_arm_torque.mode == ARM_TORQUE_CLOSED_LOOP && g_arm_torque.valid == 0xFFU);
    assert(g_arm_torque.gravity[ARM_JOINT_PITCH1] == 0.0f);

    command.torque_mode = ARM_TORQUE_GRAVITY_ONLY;
    ++command.application_request_id;
    clock_ms = 4U;
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(g_arm_torque.mode == ARM_TORQUE_GRAVITY_ONLY);
    assert(g_arm_torque.closed[ARM_JOINT_PITCH1] == 0.0f && g_arm_torque.closed[ARM_JOINT_ROLL3] == 0.0f);
    assert((last_motion[ARM_JOINT_PITCH1][3] & 0x0FU) == 0U &&
           last_motion[ARM_JOINT_PITCH1][4] == 0U && last_motion[ARM_JOINT_PITCH1][5] == 0U &&
           (last_motion[ARM_JOINT_PITCH1][6] & 0xF0U) == 0U);
    assert(g_arm_task.control.joint_pid[ARM_JOINT_PITCH1].kp == gain);
    /* Exercise all free selections through the application command and acknowledgement path. */
    for (unsigned int mask = 0U; mask < 16U; ++mask)
    {
        command.torque_mode = (ArmTorqueMode_e)(ARM_TORQUE_CUSTOM_FIRST + mask);
        ++command.application_request_id;
        arm_task_control_step(&command, arm_task_snapshot_feedback());
        assert(g_arm_application.accepted && arm_task_torque_sources(g_arm_torque.mode) == mask);
    }
    /* Start the lease-loss case with position feedback control disabled. */
    command.torque_mode = ARM_TORQUE_GRAVITY_ONLY;
    ++command.application_request_id;
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(g_arm_torque.mode == ARM_TORQUE_GRAVITY_ONLY);

    command.application_request_update = false;
    command.application_lease_valid = false;
    position_code[ARM_JOINT_PITCH1] += 150U;
    clock_ms = 5U;
    reply(ARM_JOINT_PITCH1);
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(g_arm_torque.mode == ARM_TORQUE_COMBINED);
    assert(fabsf(g_arm_task.control.applied_target_rad[ARM_JOINT_PITCH1] -
                 g_arm_task.joint_feedback[ARM_JOINT_PITCH1].angle_rad) < 0.001f);
    assert((last_motion[ARM_JOINT_PITCH1][3] & 0x0FU) != 0U || last_motion[ARM_JOINT_PITCH1][4] != 0U);
}

/** @brief RC loss and source re-arm must keep sending load-bearing commands until a real disable. */
static void test_rc_loss_hold(void)
{
    ArmTaskCommand_t command;
    const unsigned pitch = ARM_JOINT_PITCH1;
    reset_fixture(0xFFU);
    activate();
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_UP;
    input_edges = RC_SWITCH_EDGE_TO_UP;
    input_cycle();
    assert(g_arm_input.enabled);
    input_edges = 0U;

    /* Hold through silence, web fallback at DOWN and physical reconnect at a synthetic DOWN. */
    unsigned initial_disables = disable_count;
    unsigned initial_motion[ARM_JOINT_COUNT];
    memcpy(initial_motion, axis_motion, sizeof(initial_motion));
    for (clock_ms = 3U; clock_ms <= 320U; ++clock_ms)
    {
        if (clock_ms == 3U)
        {
            input_source.source = RC_SOURCE_NONE;
            remote_ctrl.rc_lost = true;
            input_ready = false;
        }
        if (clock_ms == 280U)
        {
            input_source.source = RC_SOURCE_WEB;
            ++input_source.generation;
            input_ready = true;
            remote_ctrl.rc_lost = false;
            remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_DOWN;
        }
        if (clock_ms == 290U)
        {
            input_source.source = RC_SOURCE_PHYSICAL;
            ++input_source.generation;
            input_source.rearm_required = true;
        }
        for (unsigned joint = 0U; joint < ARM_JOINT_COUNT; ++joint) { reply(joint); }
        input_cycle();
        arm_task_read_command(&command);
        assert(command.enabled && command.freeze_targets);
        arm_task_control_step(&command, arm_task_snapshot_feedback());
        assert(disable_count == initial_disables);
        if (clock_ms >= 260U)
        {
            assert(fabsf(g_arm_torque.gravity[pitch]) > 0.1f);
            assert((last_motion[pitch][3] & 0x0FU) != 0U || last_motion[pitch][4] != 0U);
        }
    }
    for (unsigned joint = 0U; joint < ARM_JOINT_COUNT; ++joint)
    {
        assert(axis_motion[joint] > initial_motion[joint]);
    }

    /* Re-arm is cleared by the first genuinely observed DOWN (even without an edge). */
    input_source.rearm_required = false;
    input_cycle();
    arm_task_read_command(&command);
    assert(!command.enabled);
    arm_task_control_step(&command, arm_task_snapshot_feedback());
    assert(disable_count == initial_disables + ARM_JOINT_COUNT);
    input_edges = RC_SWITCH_EDGE_TO_UP;
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_UP;
    input_cycle();
    assert(g_arm_input.enabled && !g_arm_input.freeze_targets && !g_arm_input.hand_guiding);

    /* A physical transmitter returning already at a genuine DOWN must also disable immediately. */
    input_edges = 0U;
    input_source.source = RC_SOURCE_NONE;
    remote_ctrl.rc_lost = true;
    input_cycle();
    assert(g_arm_input.enabled && g_arm_input.freeze_targets);
    input_source.source = RC_SOURCE_PHYSICAL;
    ++input_source.generation;
    remote_ctrl.rc_lost = false;
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2] = RC_SW_DOWN;
    input_cycle();
    assert(!g_arm_input.enabled);
}

/** A frozen RC input and a USB timeout request the same hold but report distinct causes. */
static void test_hold_fault_origin(void)
{
    for (unsigned mask = 1U; mask <= 3U; ++mask)
    {
        reset_fixture(0xFFU);
        ArmTaskCommand_t cmd = {.enabled = true, .application_control = true,
            .application_lease_valid = (mask & 1U) == 0U, .freeze_targets = (mask & 2U) != 0U};
        bool recovery = false;
        (void)arm_task_update_application(&cmd, 1U, true, &recovery);
        FaultCode_t first = g_arm_application.fault_code;
        assert(g_arm_application.stopping && !g_arm_application.accepted);
        assert(FaultCode_Check(first) == ((mask & 1U) ? FAULT_CHECK_LEASE : FAULT_CHECK_PERMISSION));
        assert(FaultCode_Condition(first) == ((mask & 1U) ? FAULT_CONDITION_TIMEOUT : FAULT_CONDITION_DENIED));
        cmd.application_lease_valid = false;
        cmd.freeze_targets = true;
        (void)arm_task_update_application(&cmd, 2U, true, &recovery);
        assert(g_arm_application.fault_code == first);
    }
}

/** A golden packet from the Pi encoder traverses the production USB parser and H7 handoff. */
static void test_host_load_mailbox(void)
{
    uint8_t wire[BOARD_LINK_FRAME_MAX];
    uint8_t body[ARM_USB_EFFORT_BYTES] = {
        0x78, 0x56, 0x34, 0x12, 0x02, 0, 0, 0, ARM_USB_CONTROL_HOST_LOAD, 0,
        7, 0, 0, 0, 123, 0, 0, 0, 3, 0, 0, 0,
        0x38, 0xff, 0x90, 0x01, 0x58, 0x02, 0x20, 0x03,
        0xe8, 0x03, 0xb0, 0x04, 0x64, 0, 0xc4, 0x09,
    };
    ArmTaskCommand_t cmd = {.enabled=true};
    reset_fixture(255U);
    usb_control(ARM_USB_CONTROL_STOP,1U,10U,0U);
    UsbTask_TakeArmCommand(&cmd,0U);
    uint32_t lease = g_arm_usb.session.control_time_ms;
    clock_ms = 123U;
    g_arm_usb.tx_data.arm.tcp_epoch = 7U;
    size_t length = BoardLinkProtocol_Encode(ARM_USB_MESSAGE_CONTROL,11,body,sizeof(body),wire,sizeof(wire));
    assert(length > 0U);
    UsbTask_OnRx(wire,(uint32_t)length);
    usb_task_step();
    UsbTask_TakeArmCommand(&cmd,123U);
    assert(cmd.host_load_id==2U && cmd.host_load_epoch==7U && cmd.host_load_stamp==123U);
    assert(cmd.host_load_nm[0]==-1.0f && cmd.host_load_nm[6]==0.5f && cmd.host_opening==0.25f);
    assert(!cmd.application_request_update && !cmd.target_update_mask);
    assert(g_arm_usb.session.control_time_ms == lease);
    UsbTask_TakeArmCommand(&cmd,159U);
    assert(cmd.host_load_id==0U);
}

/** Both wheel directions select once. A repeated edge cannot reset an active or faulted epoch. */
static void test_tcp_switch(void)
{
    reset_fixture(255);
    remote_ctrl.rc.s[REMOTE_SWITCH_SW1]=RC_SW_UP;
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2]=RC_SW_UP;
    input_edges=RC_SWITCH_EDGE_TO_UP;
    input_cycle();
    input_edges=0;
    remote_ctrl.rc.s[REMOTE_SWITCH_SW2]=RC_SW_MID;
    for (unsigned attempt=0;attempt<2;++attempt) {
        ++clock_ms;
        input_iw_edges=attempt ? RC_IW_EDGE_ENTER_DOWN : RC_IW_EDGE_ENTER_UP;
        input_cycle();
        uint32_t epoch=g_arm_input.tcp_epoch;
        assert(epoch && g_arm_input.enabled);
        ++clock_ms;
        input_iw_edges=RC_IW_EDGE_LEAVE_DOWN;
        input_cycle();
        assert(g_arm_input.tcp_epoch==epoch);
        remote_ctrl.rc.s[REMOTE_SWITCH_SW1]=RC_SW_MID;
        input_iw_edges=0;
        input_cycle();
        assert(!g_arm_input.tcp_epoch);
        remote_ctrl.rc.s[REMOTE_SWITCH_SW1]=RC_SW_UP;
    }
}

/** The actual motor dispatch must retain PD, record the applied load, and drop a stale sample. */
static void test_host_load_owner(uint32_t offset_ms)
{
    reset_fixture(255U);
    for (unsigned i = 0; i < 8U; ++i) { position_code[i] = 32768U; }
    activate();
    g_arm_task.control.motion_limit[ARM_JOINT_YAW] = initial_arm.control.motion_limit[ARM_JOINT_YAW];
    g_arm_task.gripper.view.homed = true;
    g_arm_task.gripper.view.closed_coordinate_rad = 0.0f;
    hal_offset_ms = offset_ms;
    ArmTaskCommand_t input = {.enabled=true,.application_control=true,.application_session=42U,
        .application_lease_valid=true,.gripper_lease_valid=true,.tcp_epoch=24U,
        .host_load_id=100U,.host_load_epoch=24U,.host_opening=-1.0f};
    input.host_load_nm[0] = 1.0f;
    for (clock_ms=3U; clock_ms<54U; ++clock_ms)
    {
        for (unsigned i=0; i<8; ++i) { reply(i); }
        if (clock_ms==3U) { input.host_load_stamp=HAL_GetTick(); }
        uint32_t now = arm_task_snapshot_feedback();
        if (clock_ms==14U) { g_arm_task.joint_feedback[0].velocity_rad_s = 2.0f; }
        arm_task_control_step(&input,now);
        ArmTaskSnapshot_t snapshot;
        ArmTask_ReadSnapshot(&snapshot);
        if (clock_ms==13U)
        {
            assert(snapshot.host_load_receipt==100U && (snapshot.host_load_valid & 1U));
            assert(fabsf(snapshot.host_load_applied[0]-1.0f) < 0.04f);
            unsigned kp = ((unsigned)(last_motion[0][3]&15U)<<8U)|last_motion[0][4];
            assert(kp != 0U);
        }
        if (clock_ms==14U)
        {
            assert((snapshot.host_load_limited & 1U) && host.extra_joint_nm[0]==0.0f);
        }
        if (clock_ms==39U) { assert(snapshot.host_load_receipt==0U && host.phase==HOST_WAIT); }
    }
    input.tcp_epoch=25U;
    arm_task_control_step(&input,arm_task_snapshot_feedback());
    assert(host.phase==HOST_WAIT && host.id==0U);
}

/** @brief Position-only grant uses H7 integral during a trajectory and clears it on revocation. */
static void test_host_position_pid(void)
{
    reset_fixture(0xFFU);
    for (unsigned i = 0U; i < ARM_JOINT_COUNT; ++i) { position_code[i] = 32768U; }
    activate();
    g_arm_task.gripper.view.homed = true;
    ArmTaskCommand_t input = {.enabled = true, .application_control = true, .application_session = 42U,
        .application_lease_valid = true, .gripper_lease_valid = true, .tcp_epoch = 24U,
        .host_load_id = 20U, .host_load_epoch = 24U, .host_opening = -1.0f,
        .host_load_revision = ARM_USB_HOST_LOAD_POSITION_PID, .application_request_update = true,
        .application_request_id = 1U, .application_stop = true};
    input.host_load_nm[0] = 9.0f; /* Revision 2 never imports Pi torque. */
    clock_ms = 3U;
    arm_task_control_step(&input, arm_task_snapshot_feedback());
    assert(g_arm_application.completed);
    input.application_stop = false;
    for (clock_ms = 4U; clock_ms <= 45U; ++clock_ms)
    {
        for (unsigned j = 0U; j < ARM_JOINT_COUNT; ++j) { reply(j); }
        input.host_load_stamp = HAL_GetTick();
        input.application_request_update = (clock_ms - 4U) % 10U == 0U;
        input.gripper_request_update = input.application_request_update;
        if (input.application_request_update)
        {
            const uint32_t t = clock_ms - 4U;
            input.application_request_id = 2U + t / 10U;
            input.application_trajectory_time_ms = t;
            input.application_timed_reference = true;
            input.target_update_mask = 0x7FU;
            if (t == 0U)
            { memcpy(input.joint_target_rad, g_arm_task.control.applied_target_rad, sizeof(input.joint_target_rad)); }
            else { input.joint_target_rad[ARM_JOINT_YAW] += .005f; }
            input.gripper_request = (ArmGripperRequest_t){.id = input.application_request_id,
                .action = ARM_GRIPPER_ROLL, .timed_roll = true, .roll_update = true,
                .roll_target_rad = input.joint_target_rad[ARM_JOINT_ROLL3]};
        }
        arm_task_control_step(&input, arm_task_snapshot_feedback());
        assert(g_arm_application.timed_reference);
    }
    assert(g_arm_task.control.applied_target_rad[ARM_JOINT_YAW] > g_arm_task.joint_feedback[ARM_JOINT_YAW].angle_rad + .015f);
    assert(host.position_pid && host.sent_joint_nm[ARM_JOINT_YAW] > .005f && host.sent_joint_nm[ARM_JOINT_YAW] < .08f);
    input.application_request_update = input.gripper_request_update = false;

    /* Measured torque in either direction consumes the rated budget. */
    PidController_t *yaw = &g_arm_task.control.joint_pid[ARM_JOINT_YAW];
    const float feedback_nm[] = {4.5f, -8.0f, 9.0f, -10.0f, 7.0f};
    const float integral_limit_nm[] = {4.5f, 1.0f, 0.0f, 0.0f, 2.0f};
    yaw->kp = 0.0f;
    yaw->ki = 500000.0f;
    for (unsigned sample = 0U; sample < sizeof(feedback_nm) / sizeof(feedback_nm[0]); ++sample)
    {
        clock_ms = 46U + sample;
        for (unsigned j = 0U; j < ARM_JOINT_COUNT; ++j) { reply(j); }
        input.host_load_stamp = HAL_GetTick();
        uint32_t now = arm_task_snapshot_feedback();
        g_arm_task.motor_feedback[ARM_JOINT_YAW].torque_nm = feedback_nm[sample];
        g_arm_task.motor_feedback[ARM_JOINT_ROLL3].torque_nm = 0.0f;
        g_arm_task.motor_feedback[ARM_JOINT_GRIP].torque_nm = sample == 0U ? 1.1f : -1.6f;
        arm_task_control_step(&input, now);
        assert(yaw->i_output == integral_limit_nm[sample]);
        /* The jaw motor can be the limiting motor for wrist rotation. */
        const float wrist_limit = g_arm_task.control.joint_pid[ARM_JOINT_ROLL3].improvement.integral_limit;
        assert(fabsf(wrist_limit - (sample == 0U ? 0.5f : 0.0f)) < .0001f);
        assert(yaw->improvement.integral_limit == integral_limit_nm[sample]);
        assert(fabsf(host.sent_joint_nm[ARM_JOINT_YAW] - 2.0f * integral_limit_nm[sample]) < .04f);
    }

    input.enabled = false;
    ++clock_ms;
    arm_task_control_step(&input, arm_task_snapshot_feedback());
    assert(!host.position_pid && !g_arm_position_pid.seeded_mask && yaw->i_output == 0.0f);
}

int main(int argc, char **argv)
{
    initial_arm=g_arm_task;
    test_fault_code_and_stop_latch();
    if (argc == 2 && strcmp(argv[1], "--faults-only") == 0) {
        puts("PASS timed reference admission, limit faults and STOP latch");
        return 0;
    }
    if (ARM_INPUT_SOURCE == ARM_INPUT_SOURCE_DEBUG_LINK) {
        test_independent_axes(); test_debug_configuration(); test_zero_requests();
    }
    test_host_load_mailbox();
    test_host_position_pid();
    test_tcp_switch();
    test_host_load_owner(0U);
    test_host_load_owner(5000U);
    test_host_load_owner(UINT32_MAX-10U); /* HAL wraps during active control. */
    test_usb_home_parameters();
    test_gripper_failure_does_not_disable_pair();
    test_usb_independent_motors();
    test_single_axis_replaces_previous_motion();
    test_motion_limit_switch();
    test_enable_holds_initial_position();
    test_hold_fault_origin();
    test_stop_keeps_braked_target(false);
    test_stop_keeps_braked_target(true);
    test_timed_stop_holds_all_axes();
    test_gripper_follows_measured_roll();
    test_stream_motor_owner_progress();
    test_motion_cadence();
    test_tick_wrap(); test_input_source_and_contract();
    test_transmission_and_continuous_roll();
    test_dm_joint_mapping();
    test_rs05_pair_recovery();
    test_usb_application_control();
    test_roll2_sweep_gravity_direction();
    test_gravity_outside_sampled_angles();
    test_dynamics_sources();
    test_hand_assist_model();
    test_measured_motion_output();
    test_gripper_hold_after_disable();
    test_hand_guiding();
    test_local_home();
    test_remote_pose_action();
    test_remote_gripper_stick();
    test_torque_observation_modes();
    test_rc_loss_hold();
    test_control_limits();test_usb_zero();test_usb_drive_target();
    puts("PASS input modes, real vendor codecs, RC, zero, limits, transmission, RS05 continuous PD and feedback wrap");
    return 0;
}
