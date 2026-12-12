"""Describe which H7 axes fail the arm's existing motion feedback gates."""

import math

JOINT_NAMES = ('Yaw', 'Pitch1', 'Roll1', 'Pitch2', 'Roll2', 'Pitch3', 'Roll3', 'Grip')


def planning_angles(angles):
    """Project the negative half-code of the Pitch1 encoder onto its mechanical zero."""
    pose = list(angles)
    # J10010L uses ±12.5 rad over 65535 intervals with a 1:1 joint transmission.
    if -0.000192 <= pose[1] < 0.0:
        pose[1] = 0.0
    return pose


def hold_errors(feedback, *, require_still=True):
    """Describe each missing condition in a stationary-hold sample."""
    errors = []
    targets = feedback.get('applied_target')
    # Enabled, lease valid, gripper homed, request accepted and complete.
    if feedback.get('flags', 0) & 0x67 != 0x67:
        errors.append('H7 尚未确认保持')
    if (not isinstance(targets, list) or len(targets) != 8 or
            any(type(a) not in (int, float) or not math.isfinite(a) for a in targets[:7])):
        errors.append('H7 保持目标无效')
    if require_still and feedback.get('joints_still') is not True:
        errors.append('关节尚未停稳')
    return errors


def held_angles(feedback, *, require_still=True):
    """Read the applied target from a completed H7 hold."""
    if hold_errors(feedback, require_still=require_still):
        return None
    return planning_angles(feedback['applied_target'][:7])


def unavailable_axes(feedback, *, require_motion_feedback=False):
    """Check motor enable, fault and validity without depending on ROS or CoRig."""
    links = feedback.get('motor_link')
    faults = feedback.get('motor_fault_mask')
    valid = feedback.get('valid_mask')
    motion_valid = feedback.get('motion_feedback_mask') if require_motion_feedback else 255
    if (not isinstance(links, list) or len(links) != 8 or
            type(faults) is not int or not 0 <= faults <= 255 or
            type(valid) is not int or type(motion_valid) is not int):
        return 'H7 电机诊断字段缺失或无效'
    masked = valid & motion_valid
    failed = []
    for index, (name, link) in enumerate(zip(JOINT_NAMES, links)):
        fault = bool(faults & (1 << index))
        if not masked & (1 << index) or link != 4 or fault:
            failed.append(f'{name}（反馈{"有效" if masked & (1 << index) else "无效"}，状态 {link}，有故障 {fault}）')
    return 'H7 电机未使能、反馈无效或故障：' + '、'.join(failed) if failed else ''
