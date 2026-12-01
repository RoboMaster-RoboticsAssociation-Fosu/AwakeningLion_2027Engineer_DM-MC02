/** @file test_arm_gripper.c @brief 真实纯状态机的坐标、归零、停止与错误测试，无电机 IO。 */
#include "arm_gripper.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const ArmGripper_t config = {
    .travel_rad = -8.6f,
    .home_speed_rad_s = 0.5f, .home_acceleration_rad_s2 = 1.0f,
    .grip_torque_limit_nm = 0.2f, .contact_torque_nm = 0.1f,
    .contact_speed_rad_s = 0.02f, .home_max_travel_rad = 1.0f,
    .level_speed_rad_s = 0.5f, .contact_duration_ms = 20U, .home_timeout_ms = 5000U,
};

/** @brief 仅在纯计算测试中让反馈跟随上次输出，不作实机或接触验证证据。 */
static void follow(ArmGripperFeedback_t *feedback, const ArmGripper_t *state)
{
    feedback->roll_velocity_rad_s = state->roll_velocity_rad_s;
    feedback->drive_velocity_rad_s = state->roll_velocity_rad_s + state->coordinate_velocity_rad_s;
    feedback->roll_rad = state->view.roll_target_rad;
    feedback->drive_rad = state->view.drive_target_rad;
    ++feedback->sequence;
}

static void test_coordinates_and_requests(void)
{
    ArmGripper_t state = config;
    ArmGripperFeedback_t feedback = {.roll_rad=2.0f, .drive_rad=5.0f, .sequence=1U, .valid=true, .ready=true};
    ArmGripperRequest_t request = {.action=ARM_GRIPPER_CAPTURE_CLOSED, .id=1U};
    uint32_t time;

    ArmGripper_Step(&state,&request,&feedback,true,true,true,0U);
    assert(state.view.homed && state.view.closed_coordinate_rad==3.0f && state.view.opening==0.0f);
    request=(ArmGripperRequest_t){.action=ARM_GRIPPER_JOG,.id=2U,.value=1.0f,
        .speed_rad_s=0.5f,.acceleration_rad_s2=1.0f};
    ArmGripper_Step(&state,&request,&feedback,true,true,true,1U);
    for(time=2U;time<3500U;++time) {
        follow(&feedback,&state);
        /* 同一动作重复到达只续租，不把每次请求解释成再张开一段。 */
        ArmGripper_Step(&state,&request,&feedback,true,true,true,time);
    }
    assert(state.view.phase==ARM_GRIPPER_DONE);
    assert(fabsf(feedback.roll_rad-2.0f)<0.0001f && fabsf(feedback.drive_rad-4.0f)<0.0001f);
    assert(fabsf(state.view.opening-1.0f/8.6f)<0.0001f);
    request=(ArmGripperRequest_t){.action=ARM_GRIPPER_CAPTURE_OPEN,.id=3U};
    ArmGripper_Step(&state,&request,&feedback,true,true,true,time++);
    assert(FaultCode_Check(state.view.fault_code) == FAULT_CHECK_PARAMETERS && state.travel_rad == -8.6f);
    request=(ArmGripperRequest_t){.action=ARM_GRIPPER_ROLL,.id=4U,.roll_update=true,.roll_target_rad=15.0f,
        .speed_rad_s=4.0f,.acceleration_rad_s2=5.0f};
    ArmGripper_Step(&state,&request,&feedback,true,true,true,time++);
    for(;time<9000U;++time) {
        follow(&feedback,&state);
        ArmGripper_Step(&state,NULL,&feedback,true,true,true,time);
    }
    assert(fabsf(state.view.roll_target_rad-15.0f)<0.0001f);
    assert(fabsf(state.view.drive_target_rad-state.view.roll_target_rad-2.0f)<0.0001f);
    assert(fabsf(state.view.opening-1.0f/8.6f)<0.0001f);
    request.id=5U; request.roll_update=false; request.action=ARM_GRIPPER_OPENING; request.value=0.5f;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,time++);
    for(;time<13000U;++time) {
        follow(&feedback,&state);
        ArmGripper_Step(&state,NULL,&feedback,true,true,true,time);
    }
    assert(fabsf(state.view.opening-0.5f)<0.0001f);
}

static void test_stop_and_invalid_config(void)
{
    ArmGripper_t state = config;
    ArmGripperFeedback_t feedback = {.sequence=1U,.valid=true,.ready=true};
    ArmGripperRequest_t request={.action=ARM_GRIPPER_JOG,.id=1U,.value=2.0f,
        .speed_rad_s=0.5f,.acceleration_rad_s2=1.0f};
    uint32_t time;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,0U);
    for(time=1U;time<300U;++time) {
        follow(&feedback,&state);
        ArmGripper_Step(&state,NULL,&feedback,true,true,true,time);
    }
    /* 失去有效指令后，制动并保持，旧终点作废。 */
    for(;time<1000U;++time) {
        follow(&feedback,&state);
        ArmGripper_Step(&state,NULL,&feedback,true,false,true,time);
    }
    assert(state.view.phase==ARM_GRIPPER_FAILED && FaultCode_Check(state.view.fault_code) == FAULT_CHECK_LEASE);
    assert(fabsf(state.view.drive_target_rad)<0.2f);
    ArmGripper_Step(&state,&request,&feedback,false,true,true,time++);
    assert(!state.view.active && !state.view.homed);
    ArmGripper_Step(&state,&request,&feedback,true,true,true,time++);
    assert(!state.view.active); /* 再使能和重发同一 id 均不重放。 */
    request.action=ARM_GRIPPER_HOME; request.id=2U; state.grip_torque_limit_nm=0.0f;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,time++);
    assert(!state.view.active && FaultCode_Check(state.view.fault_code) == FAULT_CHECK_PARAMETERS);
    state.grip_torque_limit_nm=config.grip_torque_limit_nm;
    request.action=ARM_GRIPPER_OPENING; request.id=3U;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,time++);
    assert(FaultCode_Check(state.view.fault_code) == FAULT_CHECK_CALIBRATION);
    request.action=ARM_GRIPPER_JOG; request.id=4U; request.speed_rad_s=NAN;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,time++);
    assert(FaultCode_Check(state.view.fault_code) == FAULT_CHECK_PARAMETERS && !state.view.active);
    request.id=5U; request.speed_rad_s=0.5f;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,time++);
    feedback.valid=false;
    ArmGripper_Step(&state,NULL,&feedback,true,true,true,time++);
    assert(!state.view.active && FaultCode_Check(state.view.fault_code) == FAULT_CHECK_FEEDBACK && isnan(state.view.opening));
}

static void test_home_contact_and_level(void)
{
    ArmGripper_t state = config;
    ArmGripperFeedback_t feedback={.roll_rad=9.5f,.drive_rad=9.5f,.sequence=1U,.valid=true,.ready=true};
    ArmGripperRequest_t request={.action=ARM_GRIPPER_HOME,.id=1U};
    uint32_t time;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,0U);
    assert(state.view.phase==ARM_GRIPPER_SEEKING);
    assert((state.view.home_contact_flags & 8U) != 0U);
    assert((state.view.home_contact_flags & 1U) == 0U);
    /* 反向力矩或仅速度为零不能建立闭合零点。 */
    feedback.closing_torque_nm=-0.2f;
    for(time=1U;time<80U;++time) {
        ++feedback.sequence;
        ArmGripper_Step(&state,NULL,&feedback,true,true,true,time);
    }
    assert(!state.view.homed);
    feedback.closing_torque_nm=0.15f;
    ++feedback.sequence;
    ArmGripper_Step(&state,NULL,&feedback,true,true,true,time++);
    for(;time<120U;++time) { ArmGripper_Step(&state,NULL,&feedback,true,true,true,time); }
    assert(!state.view.homed); /* 同一反馈快照重复使用不能满足持续接触。 */
    ++feedback.sequence;
    ArmGripper_Step(&state,NULL,&feedback,true,true,true,time++);
    assert(state.view.homed && state.view.phase==ARM_GRIPPER_LEVELING);
    for(;time<2500U;++time) {
        follow(&feedback,&state);
        ArmGripper_Step(&state,NULL,&feedback,true,true,true,time);
    }
    assert(state.view.phase==ARM_GRIPPER_DONE);
    assert(fabsf(state.view.roll_target_rad-3.0f*3.14159265359f)<0.0001f);
    assert(fabsf(state.view.drive_target_rad-state.view.roll_target_rad)<0.0001f);
    assert(state.view.homed && fabsf(state.view.opening)<0.0001f);
}

/** @brief 本地 HOME 重用默认回平，且不消费上位机编号。 */
static void test_local_home_request(void)
{
    ArmGripper_t state = config;
    ArmGripperFeedback_t feedback = {.roll_rad=0.2f,.drive_rad=0.2f,
        .closing_torque_nm=0.15f,.sequence=1U,.valid=true,.ready=true};
    ArmGripperRequest_t request = {.action=ARM_GRIPPER_HOME};
    state.view.request_id = 7U;
    ArmGripper_Step(&state,&request,&feedback,true,true,false,0U);
    for (uint32_t time = 1U; time <= 25U; ++time)
    {
        ++feedback.sequence;
        ArmGripper_Step(&state,NULL,&feedback,true,true,false,time);
    }
    assert(state.view.homed && state.view.phase == ARM_GRIPPER_LEVELING);
    assert(state.goal_roll_rad == 0.0f);
    assert(state.view.request_id == 7U);
    assert(state.speed_rad_s == state.level_speed_rad_s);
    assert(fabsf(state.roll_velocity_rad_s) <= state.home_acceleration_rad_s2 * 0.025f + 0.00001f);
}

/** @brief 归零回平不以开合误差为完成条件，普通动作仍需夹爪到位。 */
static void test_home_completion_uses_roll_feedback(void)
{
    ArmGripper_t state = config;
    ArmGripperFeedback_t feedback = {.roll_rad=0.02f,.drive_rad=0.1f,
        .drive_velocity_rad_s=0.3f,.sequence=1U,.valid=true,.ready=true};
    state.view.active=true;state.view.homed=true;state.view.phase=ARM_GRIPPER_LEVELING;
    state.home_sequence=true;state.speed_rad_s=0.5f;state.acceleration_rad_s2=1.0f;
    ArmGripper_Step(&state,NULL,&feedback,true,true,true,0U);
    assert(state.view.phase==ARM_GRIPPER_LEVELING); /* Roll3 尚未到位。 */
    feedback.roll_rad=0.0f;feedback.roll_velocity_rad_s=0.03f;
    ArmGripper_Step(&state,NULL,&feedback,true,true,true,1U);
    assert(state.view.phase==ARM_GRIPPER_LEVELING); /* Roll3 仍在运动。 */
    feedback.roll_velocity_rad_s=0.0f;
    ArmGripper_Step(&state,NULL,&feedback,true,true,true,2U);
    assert(state.view.phase==ARM_GRIPPER_DONE && state.view.homed);
    assert(fabsf(state.view.drive_target_rad)<0.0001f); /* 仍保持闭合目标。 */

    state = config;
    state.view.active=true;state.view.phase=ARM_GRIPPER_MOVING;
    state.speed_rad_s=0.5f;state.acceleration_rad_s2=1.0f;
    ArmGripper_Step(&state,NULL,&feedback,true,true,true,0U);
    assert(state.view.phase==ARM_GRIPPER_MOVING); /* 普通动作不能忽略开合误差。 */
}

/** @brief Feedback/permission loss cancels motion but cannot erase an established calibration. */
static void test_preserve_calibration_on_reconnect(void)
{
    ArmGripper_t state = config;
    ArmGripperFeedback_t feedback={.roll_rad=2.0f,.drive_rad=0.7f,.valid=true,.ready=true,.sequence=1U};
    ArmGripperRequest_t old={.action=ARM_GRIPPER_OPENING,.id=7U,.value=0.5f,
        .speed_rad_s=0.5f,.acceleration_rad_s2=1.0f};
    state.view.homed=true;state.view.closed_coordinate_rad=3.0f;
    state.view.request_id=7U;state.view.active=true;
    state.view.phase=ARM_GRIPPER_MOVING;state.coordinate_velocity_rad_s=0.2f;
    feedback.valid=false;
    ArmGripper_Step(&state,NULL,&feedback,true,true,true,10U);
    assert(!state.view.active && state.view.homed);
    assert(state.view.closed_coordinate_rad==3.0f);
    assert(isnan(state.view.opening) && state.coordinate_velocity_rad_s==0.0f);
    feedback.valid=true;
    ArmGripper_Step(&state,&old,&feedback,true,true,true,11U);
    assert(!state.view.active && state.view.homed); /* Old action is not replayed. */
    assert(fabsf(state.view.opening-0.5f)<0.00001f);
    state.view.active=true;
    ArmGripper_Step(&state,NULL,&feedback,false,true,true,12U);
    assert(!state.view.active && state.view.homed && state.view.closed_coordinate_rad==3.0f);
    state.view.active=true;state.home_sequence=true;
    ArmGripper_Step(&state,NULL,&feedback,false,true,true,13U);
    assert(!state.view.homed); /* Interrupted homing is still invalid. */
    state.view.homed=true;
    ArmGripper_Invalidate(&state, FAULT_NONE);
    assert(!state.view.homed); /* Explicit motor zero/debug coordinate changes still invalidate. */
}

/** @brief Absolute grip drive angle works before opening calibration and keeps the requested Roll3 goal. */
static void test_drive_target_without_calibration(void)
{
    ArmGripper_t state = config;
    ArmGripperFeedback_t feedback = {.roll_rad=2.0f,.drive_rad=5.0f,.sequence=1U,.valid=true,.ready=true};
    ArmGripperRequest_t request = {.action=ARM_GRIPPER_DRIVE_TARGET,.id=1U,.value=6.25f,
        .roll_update=true,.roll_target_rad=3.0f,.speed_rad_s=3.0f,.acceleration_rad_s2=5.0f};
    uint32_t time;
    state.travel_rad=0.0f;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,0U);
    assert(state.view.fault_code==FAULT_NONE && state.view.active && !state.view.homed);
    for(time=1U;time<4000U;++time) {
        follow(&feedback,&state);
        ArmGripper_Step(&state,&request,&feedback,true,true,true,time);
    }
    assert(state.view.phase==ARM_GRIPPER_DONE && isnan(state.view.opening));
    assert(fabsf(state.view.roll_target_rad-3.0f)<0.0001f);
    assert(fabsf(state.view.drive_target_rad-6.25f)<0.0001f);
    request.id=2U;request.value=7.0f;request.speed_rad_s=0.0f;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,time++);
    assert(FaultCode_Check(state.view.fault_code) == FAULT_CHECK_PARAMETERS && state.goal_coordinate_rad==3.25f);
    request.id=3U;request.speed_rad_s=3.0f;
    ArmGripper_Step(&state,&request,&feedback,false,true,true,time++);
    assert(FaultCode_Check(state.view.fault_code) == FAULT_CHECK_PERMISSION && !state.view.active);
}

/** @brief 开度两端包含在范围内，越界请求不得替换已有目标。 */
static void test_opening_range(void)
{
    ArmGripper_t state = config;
    ArmGripperFeedback_t feedback = {.sequence=1U,.valid=true,.ready=true};
    ArmGripperRequest_t request = {.action=ARM_GRIPPER_OPENING,.id=1U,.value=0.0f,
        .speed_rad_s=0.5f,.acceleration_rad_s2=1.0f};
    state.view.homed=true;
    state.view.closed_coordinate_rad=2.0f;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,0U);
    assert(state.view.fault_code==FAULT_NONE && state.goal_coordinate_rad==2.0f);
    request.id=2U;request.value=1.0f;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,1U);
    assert(state.view.fault_code==FAULT_NONE && fabsf(state.goal_coordinate_rad+6.6f)<0.0001f);
    request.id=3U;request.value=-0.001f;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,2U);
    assert(FaultCode_Check(state.view.fault_code) == FAULT_CHECK_POSITION && fabsf(state.goal_coordinate_rad+6.6f)<0.0001f);
    request.id=4U;request.value=1.001f;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,3U);
    assert(FaultCode_Check(state.view.fault_code) == FAULT_CHECK_POSITION && fabsf(state.goal_coordinate_rad+6.6f)<0.0001f);
}

/** @brief 关闭限速时租约超时保持最后目标；参数故障仍采用故障停车。 */
static void test_motion_limit_switch(void)
{
    ArmGripper_t state = config;
    ArmGripperFeedback_t feedback = {.roll_rad=2.0f,.drive_rad=5.0f,.sequence=1U,.valid=true,.ready=true};
    ArmGripperRequest_t request = {.action=ARM_GRIPPER_DRIVE_TARGET,.id=1U,.value=6.0f,
        .roll_update=true,.roll_target_rad=3.0f};
    ArmGripper_Step(&state,&request,&feedback,true,true,false,0U);
    assert(state.view.active && state.view.fault_code==FAULT_NONE);
    assert(state.view.roll_target_rad==3.0f && state.view.drive_target_rad==6.0f);
    ArmGripper_Step(&state,NULL,&feedback,true,false,false,1U);
    assert(state.view.phase==ARM_GRIPPER_FAILED && FaultCode_Check(state.view.fault_code) == FAULT_CHECK_LEASE);
    assert(state.view.roll_target_rad==3.0f && state.view.drive_target_rad==6.0f);
    request.id=2U;
    ArmGripper_Step(&state,&request,&feedback,true,true,false,2U);
    ArmGripper_Step(&state,NULL,&feedback,true,true,true,3U);
    assert(state.view.phase==ARM_GRIPPER_FAILED && FaultCode_Check(state.view.fault_code) == FAULT_CHECK_PARAMETERS);
    assert(state.view.roll_target_rad==2.0f && state.view.drive_target_rad==5.0f);
}

/** @brief 自动归零整组参数按单次请求校验提交，错误值不覆盖原配置。 */
static void test_online_home_parameters(void)
{
    ArmGripper_t state = config;
    ArmGripperFeedback_t feedback = {.sequence=1U,.valid=true,.ready=true};
    ArmGripperRequest_t request = {.action=ARM_GRIPPER_HOME,.id=1U,
        .home_parameters_present=true,.home_parameters={0.3f,0.6f,1.0f,0.4f,0.02f,2.0f,0.2f},
        .home_contact_duration_ms=100U,.home_timeout_ms=5000U};
    request.home_parameters[3]=2.0f;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,0U);
    assert(FaultCode_Check(state.view.fault_code) == FAULT_CHECK_PARAMETERS && state.grip_torque_limit_nm==config.grip_torque_limit_nm);
    request.id=2U;request.home_parameters[3]=0.4f;
    ArmGripper_Step(&state,&request,&feedback,true,true,true,1U);
    assert(state.view.phase==ARM_GRIPPER_SEEKING && state.home_speed_rad_s==0.3f);
    assert(state.home_max_travel_rad==2.0f && state.contact_duration_ms==100U);
    assert(state.view.opposing_torque_limit_nm==1.0f && state.home_timeout_ms==5000U);
}

int main(void)
{
    test_online_home_parameters();
    test_motion_limit_switch();
    test_opening_range();
    test_preserve_calibration_on_reconnect();
    {
        float velocity=0.5f;
        float position=ArmMotion_Advance(0.0f,&velocity,0.00001f,1.0f,1.0f,0.001f,false);
        assert(fabsf(velocity-0.5f)<=0.001001f && position>0.00001f);
    }
    test_coordinates_and_requests();
    test_stop_and_invalid_config();
    test_home_contact_and_level();
    test_local_home_request();
    test_home_completion_uses_roll_feedback();
    test_drive_target_without_calibration();
    puts("PASS signed travel, coupled continuous roll, fresh action, explicit limits, stop, contact and homing");
    return 0;
}
