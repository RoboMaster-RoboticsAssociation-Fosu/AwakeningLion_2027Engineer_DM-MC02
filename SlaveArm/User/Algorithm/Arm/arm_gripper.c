/** @file arm_gripper.c @brief 保留 Roll3 累计圈数的开度、标定及归零状态机。 */
#include "arm_gripper.h"

#include <math.h>
#include <stddef.h>

/** @brief 含边界的有限正参数校验；不把 NaN/Inf 隐式转换成有效配置。 */
static bool arm_gripper_positive(float value)
{
    return isfinite(value) && value > 0.0f;
}

/** @brief 自动寻零和回水平的完整前置配置；同时供动作准入与上位机能力显示使用。 */
static bool arm_gripper_home_configured(const ArmGripper_t *gripper)
{
    return isfinite(gripper->travel_rad) && fabsf(gripper->travel_rad) > 0.0f &&
        arm_gripper_positive(gripper->home_speed_rad_s) &&
        arm_gripper_positive(gripper->home_acceleration_rad_s2) &&
        arm_gripper_positive(gripper->grip_torque_limit_nm) &&
        arm_gripper_positive(gripper->contact_torque_nm) && gripper->contact_torque_nm <= gripper->grip_torque_limit_nm &&
        arm_gripper_positive(gripper->contact_speed_rad_s) &&
        arm_gripper_positive(gripper->home_max_travel_rad) && gripper->home_max_travel_rad <= fabsf(gripper->travel_rad) &&
        arm_gripper_positive(gripper->level_speed_rad_s) && gripper->contact_duration_ms > 0U &&
        gripper->home_timeout_ms > gripper->contact_duration_ms;
}

/** @brief 标量梯形限速；制动距离决定目标速度，停止时不再追赶旧终点。 */
float ArmMotion_Advance(float position, float *velocity, float goal,
                                  float speed, float acceleration, float dt, bool stop)
{
    float distance = goal - position;
    float desired = stop ? 0.0f : copysignf(fminf(speed, sqrtf(2.0f * acceleration * fabsf(distance))), distance);
    float previous = *velocity;
    float change = acceleration * dt;
    float next;

    *velocity += fminf(fmaxf(desired - *velocity, -change), change);
    next = position + 0.5f * (previous + *velocity) * dt;
    if (!stop && ((goal - next) * distance <= 0.0f) && fabsf(previous) <= change)
    {
        /* 只在本周期允许减至零时贴合终点；运动中替换为很近/反向目标时，
         * 继续按加速度制动，不能因跨过新终点而瞬间把非零速度清零。
         */
        next = goal;
        *velocity = 0.0f;
    }
    return next;
}

void ArmGripper_CancelMotion(ArmGripper_t *gripper, FaultCode_t reason)
{
    if (gripper == NULL) { return; }
    gripper->view.active = false;
    gripper->view.phase = ARM_GRIPPER_FAILED;
    gripper->view.fault_code = reason;
    gripper->coordinate_velocity_rad_s = 0.0f;
    gripper->roll_velocity_rad_s = 0.0f;
    gripper->timed_roll = false;
    gripper->contact_started = false;
    /* 未完成的寻零不能建立基准；普通失联/失能只取消动作，保留既有标定。 */
    if (gripper->home_sequence)
    {
        gripper->view.homed = false;
        gripper->view.opening = NAN;
    }
    gripper->home_sequence = false;
}

void ArmGripper_Invalidate(ArmGripper_t *gripper, FaultCode_t reason)
{
    if (gripper == NULL) { return; }
    ArmGripper_CancelMotion(gripper, reason);
    gripper->view.homed = false;
    gripper->view.opening = NAN;
}

/** @brief 没有闭合偏置时不伪造开度；反馈开度不钳位，以便观察端点越界。 */
static void arm_gripper_observe(ArmGripper_t *gripper,
                                const ArmGripperFeedback_t *feedback)
{
    gripper->view.configured_travel_rad = gripper->travel_rad;
    gripper->view.home_configured = arm_gripper_home_configured(gripper);
    /* 未配置归零参数时没有可用的夹持限力，明确发布 0 表示不启用。 */
    gripper->view.opposing_torque_limit_nm = arm_gripper_positive(gripper->grip_torque_limit_nm)
        ? gripper->grip_torque_limit_nm : 0.0f;
    gripper->view.opening = gripper->view.homed && feedback->valid &&
        isfinite(gripper->travel_rad) && fabsf(gripper->travel_rad) > 0.0f
        ? (feedback->drive_rad - feedback->roll_rad - gripper->view.closed_coordinate_rad) /
          gripper->travel_rad : NAN;
}

/** @brief Admit a fresh action and prepare its goals without advancing the state machine. */
static void arm_gripper_apply_request(ArmGripper_t *gripper, const ArmGripperRequest_t *request,
                                      const ArmGripperFeedback_t *feedback, float coordinate,
                                      bool lease_valid, bool motion_limit_enabled, uint32_t now_ms)
{
    FaultCode_t rejected = FAULT_NONE;
    float goal = coordinate;
    float speed = request->speed_rad_s;
    float acceleration = request->acceleration_rad_s2;

    if (request->action == ARM_GRIPPER_STOP)
    {
        gripper->timed_roll = false;
        if (gripper->view.active) { gripper->view.phase = ARM_GRIPPER_STOPPING; }
        else { gripper->view.phase = ARM_GRIPPER_DONE; }
        gripper->view.fault_code = FAULT_NONE;
        if (gripper->home_sequence) { gripper->view.homed = false; }
        gripper->home_sequence = false;
    }
    else if (!lease_valid) { rejected = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_LEASE, FAULT_CONDITION_TIMEOUT); }
    else if (request->action == ARM_GRIPPER_CAPTURE_CLOSED)
    {
        /* 人工确认的是当前实际端点，不把尚在运动或仅写入的目标记录为标定。 */
        if (fabsf(feedback->roll_velocity_rad_s) > 0.02f ||
            fabsf(feedback->drive_velocity_rad_s - feedback->roll_velocity_rad_s) > 0.02f ||
            gripper->view.phase == ARM_GRIPPER_MOVING || gripper->view.phase == ARM_GRIPPER_SEEKING ||
            gripper->view.phase == ARM_GRIPPER_LEVELING || gripper->view.phase == ARM_GRIPPER_STOPPING)
        {
            rejected = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID);
        }
        else
        {
            gripper->view.closed_coordinate_rad = coordinate;
            gripper->view.homed = true;
            gripper->view.fault_code = FAULT_NONE;
            gripper->view.phase = ARM_GRIPPER_DONE;
        }
    }
    else
    {
        if (!isfinite(request->value) || (request->action != ARM_GRIPPER_DRIVE_TARGET &&
            (!isfinite(gripper->travel_rad) || fabsf(gripper->travel_rad) <= 0.0f)))
        { rejected = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID); }
        else if (request->action == ARM_GRIPPER_JOG)
        {
            /* value>0 张开，value<0 闭合；禁止把开度字段临时解释成电机角。 */
            if (request->value == 0.0f) { rejected = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID); }
            else if (fabsf(request->value) > fabsf(gripper->travel_rad)) { rejected = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_TRAVEL, FAULT_CONDITION_ABOVE); }
            goal += copysignf(1.0f, gripper->travel_rad) * request->value;
        }
        else if (request->action == ARM_GRIPPER_DRIVE_TARGET)
        {
            /* 电机角目标不依赖开度标定；保持两轴限速/限力和后续控制侧范围检查。
             * 将最终驱动角g与Roll3目标r还原为开合坐标c，不改变已有闭合基准。
             */
            float roll_goal = request->roll_update ? request->roll_target_rad
                : (gripper->view.active ? gripper->view.roll_target_rad : feedback->roll_rad);
            goal = request->value - roll_goal;
            if (!isfinite(goal)) { rejected = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID); }
        }
        else if (request->action == ARM_GRIPPER_OPENING)
        {
            if (!gripper->view.homed) { rejected = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_CALIBRATION, FAULT_CONDITION_MISSING); }
            else if (request->value < 0.0f || request->value > 1.0f)
            { rejected = request->value < 0.0f
                ? FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_POSITION, FAULT_CONDITION_BELOW)
                : FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_POSITION, FAULT_CONDITION_ABOVE); }
            goal = gripper->view.closed_coordinate_rad + request->value * gripper->travel_rad;
        }
        else if (request->action == ARM_GRIPPER_ROLL)
        {
            /* 未归零也可保持当前 c 联动 Roll3，但不能据此伪造绝对开度。 */
            goal = request->timed_roll ? request->value :
                (gripper->view.active && gripper->action == ARM_GRIPPER_ROLL && !gripper->timed_roll
                    ? gripper->goal_coordinate_rad : coordinate);
        }
        else if (request->action == ARM_GRIPPER_HOME)
        {
            if (request->home_parameters_present)
            {
                /* 候选组完整校验后提交，拒绝非法请求时不改变已配置参数。 */
                ArmGripper_t candidate = *gripper;
                candidate.home_speed_rad_s = request->home_parameters[0];
                candidate.home_acceleration_rad_s2 = request->home_parameters[1];
                candidate.grip_torque_limit_nm = request->home_parameters[2];
                candidate.contact_torque_nm = request->home_parameters[3];
                candidate.contact_speed_rad_s = request->home_parameters[4];
                candidate.home_max_travel_rad = request->home_parameters[5];
                candidate.level_speed_rad_s = request->home_parameters[6];
                candidate.contact_duration_ms = request->home_contact_duration_ms;
                candidate.home_timeout_ms = request->home_timeout_ms;
                if (!arm_gripper_home_configured(&candidate) ||
                    (request->roll_update && !isfinite(request->roll_target_rad)))
                { rejected = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID); }
                else
                {
                    gripper->home_speed_rad_s = candidate.home_speed_rad_s;
                    gripper->home_acceleration_rad_s2 = candidate.home_acceleration_rad_s2;
                    gripper->grip_torque_limit_nm = candidate.grip_torque_limit_nm;
                    gripper->contact_torque_nm = candidate.contact_torque_nm;
                    gripper->contact_speed_rad_s = candidate.contact_speed_rad_s;
                    gripper->home_max_travel_rad = candidate.home_max_travel_rad;
                    gripper->level_speed_rad_s = candidate.level_speed_rad_s;
                    gripper->contact_duration_ms = candidate.contact_duration_ms;
                    gripper->home_timeout_ms = candidate.home_timeout_ms;
                }
            }
            speed = gripper->home_speed_rad_s;
            acceleration = gripper->home_acceleration_rad_s2;
            if (!arm_gripper_home_configured(gripper))
            { rejected = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID); }
            goal -= copysignf(gripper->home_max_travel_rad, gripper->travel_rad);
        }
        else { rejected = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID); }
        if ((motion_limit_enabled || request->action == ARM_GRIPPER_HOME) &&
            (!arm_gripper_positive(speed) || !arm_gripper_positive(acceleration)))
        { rejected = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID); }
        if ((request->roll_update && !isfinite(request->roll_target_rad)) ||
            (request->timed_roll && !isfinite(request->roll_velocity_rad_s)))
        { rejected = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_START, FAULT_OBJECT_GRIP, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID); }
        if (rejected == FAULT_NONE)
        {
            if (!gripper->view.active)
            {
                gripper->coordinate_target_rad = coordinate;
                gripper->view.roll_target_rad = feedback->roll_rad;
                gripper->coordinate_velocity_rad_s = 0.0f;
                gripper->roll_velocity_rad_s = 0.0f;
            }
            gripper->view.active = true;
            gripper->action = request->action;
            gripper->timed_roll = request->timed_roll;
            if (gripper->timed_roll)
            {
                gripper->coordinate_target_rad = goal;
                gripper->coordinate_velocity_rad_s = 0.0f;
                gripper->view.roll_target_rad = request->roll_target_rad;
                gripper->roll_velocity_rad_s = request->roll_velocity_rad_s;
            }
            gripper->view.fault_code = FAULT_NONE;
            gripper->goal_roll_rad = request->roll_update ? request->roll_target_rad : gripper->view.roll_target_rad;
            gripper->goal_coordinate_rad = goal;
            gripper->speed_rad_s = speed;
            gripper->acceleration_rad_s2 = acceleration;
            gripper->home_sequence = request->action == ARM_GRIPPER_HOME;
            gripper->view.phase = gripper->home_sequence ? ARM_GRIPPER_SEEKING : ARM_GRIPPER_MOVING;
            gripper->start_time_ms = now_ms;
            gripper->search_start_rad = coordinate;
            gripper->contact_started = false;
            if (gripper->home_sequence)
            {
                /* 临时归零诊断：新动作丢弃旧样本；定位完成后移除。 */
                gripper->view.home_closing_torque_nm = NAN;
                gripper->view.home_relative_speed_rad_s = NAN;
                gripper->view.home_contact_elapsed_ms = 0U;
                gripper->view.home_contact_flags = 0U;
                gripper->view.homed = false;
            }
        }
    }
    if (rejected != FAULT_NONE)
    {
        /* 非法新请求取消旧动作，避免界面显示失败但旧运动仍继续。 */
        gripper->timed_roll = false;
        gripper->view.fault_code = rejected;
        if (gripper->view.active) { gripper->view.phase = ARM_GRIPPER_STOPPING; }
        else { gripper->view.phase = ARM_GRIPPER_FAILED; }
        if (gripper->home_sequence) { gripper->view.homed = false; }
        gripper->home_sequence = false;
    }
}

/** @brief Check the homing deadline and turn a sustained contact into a leveling target. */
static void arm_gripper_progress_home(ArmGripper_t *gripper, const ArmGripperFeedback_t *feedback,
                                      float coordinate, uint32_t now_ms)
{
    if (gripper->view.phase == ARM_GRIPPER_SEEKING || gripper->view.phase == ARM_GRIPPER_LEVELING)
    {
        if ((uint32_t)(now_ms - gripper->start_time_ms) >= gripper->home_timeout_ms)
        {
            gripper->view.fault_code = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_RUN, FAULT_OBJECT_GRIP, FAULT_CHECK_DEADLINE, FAULT_CONDITION_TIMEOUT);
            gripper->view.phase = ARM_GRIPPER_STOPPING;
            gripper->view.homed = false;
            gripper->home_sequence = false;
        }
    }
    if (gripper->view.phase == ARM_GRIPPER_SEEKING)
    {
        /* 临时归零诊断：暴露同周期的判定输入；定位完成后移除。 */
        float relative_speed = feedback->drive_velocity_rad_s - feedback->roll_velocity_rad_s;
        bool torque_met = feedback->closing_torque_nm >= gripper->contact_torque_nm;
        bool speed_met = fabsf(relative_speed) <= gripper->contact_speed_rad_s;
        bool contact = torque_met && speed_met;
        gripper->view.home_closing_torque_nm = feedback->closing_torque_nm;
        gripper->view.home_relative_speed_rad_s = relative_speed;
        if (!contact) { gripper->contact_started = false; }
        else if (feedback->sequence != gripper->contact_sequence)
        {
            if (!gripper->contact_started)
            {
                gripper->contact_start_ms = now_ms;
                gripper->contact_started = true;
            }
            else if ((uint32_t)(now_ms - gripper->contact_start_ms) >= gripper->contact_duration_ms)
            {
                const float pi = 3.14159265359f;
                gripper->view.closed_coordinate_rad = coordinate;
                gripper->view.homed = true;
                gripper->coordinate_target_rad = coordinate;
                gripper->goal_coordinate_rad = coordinate;
                gripper->coordinate_velocity_rad_s = 0.0f;
                gripper->goal_roll_rad = roundf(feedback->roll_rad / pi) * pi;
                gripper->speed_rad_s = gripper->level_speed_rad_s;
                gripper->view.phase = ARM_GRIPPER_LEVELING;
            }
        }
        gripper->view.home_contact_elapsed_ms = gripper->contact_started
            ? (uint32_t)(now_ms - gripper->contact_start_ms) : 0U;
        gripper->view.home_contact_flags = 8U | (torque_met ? 1U : 0U) |
            (speed_met ? 2U : 0U) | (gripper->contact_started ? 4U : 0U);
        gripper->contact_sequence = feedback->sequence;
        if (gripper->view.phase == ARM_GRIPPER_SEEKING &&
            (fabsf(coordinate - gripper->search_start_rad) >= gripper->home_max_travel_rad ||
             fabsf(gripper->goal_coordinate_rad - gripper->coordinate_target_rad) < 0.00001f))
        {
            gripper->view.fault_code = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_RUN, FAULT_OBJECT_GRIP, FAULT_CHECK_TRAVEL, FAULT_CONDITION_ABOVE);
            gripper->view.phase = ARM_GRIPPER_STOPPING;
            gripper->home_sequence = false;
        }
    }
}

void ArmGripper_Step(ArmGripper_t *gripper,
                     const ArmGripperRequest_t *request, const ArmGripperFeedback_t *feedback,
                     bool enabled, bool lease_valid, bool motion_limit_enabled, uint32_t now_ms)
{
    float coordinate;
    float dt;
    uint32_t elapsed_ms;
    bool fresh_request;

    if (gripper == NULL || feedback == NULL) { return; }
    elapsed_ms = gripper->time_initialized ? (uint32_t)(now_ms - gripper->last_time_ms) : 0U;
    dt = (float)(elapsed_ms > 20U ? 20U : elapsed_ms) * 0.001f;
    gripper->last_time_ms = now_ms;
    gripper->time_initialized = true;
    /* H7 本地 owner 提交一次性动作，USB 仍按非零请求编号去重和回报。 */
    bool local_request = request != NULL && request->id == 0U;
    fresh_request = request != NULL && request->action != ARM_GRIPPER_NONE &&
        (local_request || request->id != gripper->view.request_id);
    if (!enabled || !feedback->valid || !feedback->ready)
    {
        if (fresh_request && !local_request) { gripper->view.request_id = request->id; }
        if (gripper->view.active || fresh_request)
        {
            ArmGripper_CancelMotion(gripper, !enabled ? FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_RUN, FAULT_OBJECT_GRIP, FAULT_CHECK_PERMISSION, FAULT_CONDITION_DENIED) : FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_RUN, FAULT_OBJECT_COUPLED_PAIR, FAULT_CHECK_FEEDBACK, FAULT_CONDITION_MISSING));
        }
        arm_gripper_observe(gripper, feedback);
        return;
    }
    coordinate = feedback->drive_rad - feedback->roll_rad;
    if (!isfinite(coordinate) || !isfinite(feedback->roll_velocity_rad_s) ||
        !isfinite(feedback->drive_velocity_rad_s) || !isfinite(feedback->closing_torque_nm))
    {
        if (fresh_request && !local_request) { gripper->view.request_id = request->id; }
        ArmGripper_CancelMotion(gripper, FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_RUN, FAULT_OBJECT_COUPLED_PAIR, FAULT_CHECK_FEEDBACK, FAULT_CONDITION_INVALID));
        gripper->view.opening = NAN;
        return;
    }
    if (elapsed_ms > 20U && gripper->view.active)
    {
        /* owner 长时间未运行，不能积分补跑旧目标；用新鲜反馈建立停止保持。 */
        gripper->coordinate_target_rad = coordinate;
        gripper->view.roll_target_rad = feedback->roll_rad;
        gripper->coordinate_velocity_rad_s = 0.0f;
        gripper->roll_velocity_rad_s = 0.0f;
        gripper->view.phase = ARM_GRIPPER_DONE;
        gripper->view.fault_code = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_RUN, FAULT_OBJECT_GRIP, FAULT_CHECK_PERIOD, FAULT_CONDITION_TIMEOUT);
        gripper->timed_roll = false;
        if (gripper->home_sequence) { gripper->view.homed = false; }
        gripper->home_sequence = false;
        /* The interrupted result belongs to the previous request. Explicit STOP can
         * still be acknowledged, while the application owner rejects new motion. */
        if (fresh_request && request->action != ARM_GRIPPER_STOP) { fresh_request = false; }
    }
    if (!lease_valid && gripper->view.active &&
        (gripper->view.phase == ARM_GRIPPER_MOVING || gripper->view.phase == ARM_GRIPPER_SEEKING ||
         gripper->view.phase == ARM_GRIPPER_LEVELING))
    {
        gripper->view.phase = ARM_GRIPPER_STOPPING;
        gripper->timed_roll = false;
        gripper->view.fault_code = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_RUN, FAULT_OBJECT_GRIP, FAULT_CHECK_LEASE, FAULT_CONDITION_TIMEOUT);
        if (gripper->home_sequence) { gripper->view.homed = false; }
        gripper->home_sequence = false;
    }
    if (fresh_request)
    {
        if (!local_request) { gripper->view.request_id = request->id; }
        arm_gripper_apply_request(gripper, request, feedback, coordinate, lease_valid, motion_limit_enabled, now_ms);
    }
    if (gripper->view.active)
    {
        arm_gripper_progress_home(gripper, feedback, coordinate, now_ms);
        bool stopping = gripper->view.phase == ARM_GRIPPER_STOPPING;
        if (!gripper->timed_roll && (gripper->view.phase == ARM_GRIPPER_MOVING ||
            gripper->view.phase == ARM_GRIPPER_SEEKING || gripper->view.phase == ARM_GRIPPER_LEVELING || stopping))
        {
            /* 运行中重新开启限速时，旧动作可能没有有效限速参数，立即捕获反馈并报错。 */
            if ((motion_limit_enabled || gripper->home_sequence) &&
                (!arm_gripper_positive(gripper->speed_rad_s) || !arm_gripper_positive(gripper->acceleration_rad_s2)))
            {
                gripper->view.fault_code = FaultCode_Make(FAULT_MODULE_GRIPPER, FAULT_PHASE_RUN, FAULT_OBJECT_GRIP, FAULT_CHECK_PARAMETERS, FAULT_CONDITION_INVALID);
                gripper->view.phase = ARM_GRIPPER_STOPPING;
                gripper->home_sequence = false;
                gripper->coordinate_velocity_rad_s = 0.0f;
                gripper->roll_velocity_rad_s = 0.0f;
                stopping = true;
            }
            /* 寻零/回水平使用独立标定参数，始终保留其限速；普通运动可关闭插值。 */
            if ((motion_limit_enabled || gripper->home_sequence) &&
                arm_gripper_positive(gripper->speed_rad_s) && arm_gripper_positive(gripper->acceleration_rad_s2))
            {
                gripper->coordinate_target_rad = ArmMotion_Advance(gripper->coordinate_target_rad,
                    &gripper->coordinate_velocity_rad_s, gripper->goal_coordinate_rad,
                    gripper->speed_rad_s, gripper->acceleration_rad_s2, dt, stopping);
                gripper->view.roll_target_rad = ArmMotion_Advance(gripper->view.roll_target_rad,
                    &gripper->roll_velocity_rad_s, gripper->goal_roll_rad,
                    gripper->speed_rad_s, gripper->acceleration_rad_s2, dt, stopping);
            }
            else
            {
                gripper->coordinate_velocity_rad_s = 0.0f;
                gripper->roll_velocity_rad_s = 0.0f;
                if (!stopping)
                {
                    gripper->coordinate_target_rad = gripper->goal_coordinate_rad;
                    gripper->view.roll_target_rad = gripper->goal_roll_rad;
                }
            }
            if (stopping && gripper->coordinate_velocity_rad_s == 0.0f && gripper->roll_velocity_rad_s == 0.0f)
            {
                /* 正常停车和租约超时保持制动后的联动目标。夹爪故障仍就地收尾。 */
                if (gripper->view.fault_code != FAULT_NONE &&
                    FaultCode_Check(gripper->view.fault_code) != FAULT_CHECK_LEASE)
                {
                    gripper->coordinate_target_rad = coordinate;
                    gripper->view.roll_target_rad = feedback->roll_rad;
                }
                gripper->view.phase = gripper->view.fault_code == FAULT_NONE ? ARM_GRIPPER_DONE : ARM_GRIPPER_FAILED;
            }
            else if (gripper->view.phase != ARM_GRIPPER_SEEKING && !stopping &&
                gripper->coordinate_target_rad == gripper->goal_coordinate_rad &&
                gripper->view.roll_target_rad == gripper->goal_roll_rad &&
                fabsf(gripper->goal_roll_rad - feedback->roll_rad) < 0.01f &&
                gripper->coordinate_velocity_rad_s == 0.0f && gripper->roll_velocity_rad_s == 0.0f &&
                fabsf(feedback->roll_velocity_rad_s) < 0.02f &&
                /* 自动归零已建立闭合基准，回水平只按 Roll3 到位/停止判定；
                 * 普通夹爪动作仍要求开合坐标到位且驱动轴停止。 */
                ((gripper->home_sequence && gripper->view.phase == ARM_GRIPPER_LEVELING) ||
                 (fabsf(gripper->goal_coordinate_rad - coordinate) < 0.01f &&
                  fabsf(feedback->drive_velocity_rad_s) < 0.02f)))
            {
                gripper->view.phase = ARM_GRIPPER_DONE;
                gripper->home_sequence = false;
            }
        }
        gripper->view.drive_target_rad = gripper->view.roll_target_rad + gripper->coordinate_target_rad;
    }
    arm_gripper_observe(gripper, feedback);
}
