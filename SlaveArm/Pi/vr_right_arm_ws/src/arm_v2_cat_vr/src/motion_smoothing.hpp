#pragma once
#include <array>
#include <optional>
#include <stdexcept>
#include <string>
#include <ruckig/ruckig.hpp>

namespace arm_v2_cat::vr {
/** Published motion state. Candidates are committed by the shared actuator owner only after collision checks. */
struct MotionState {
    std::array<double, 7> position{}, velocity{}, acceleration{};
};
/** Generate a jerk-limited sample for the coordinated joint target. A missing goal means controlled braking, not an old target.
 * Limits are explicit simulation policy; no acceleration/jerk rating is invented for physical motors.
 * Rejected candidates do not alter current. Safety collision holds may reset state immediately.
 */
inline MotionState smooth_sample(const MotionState &current, const std::optional<std::array<double, 7>> &goal,
                                const std::array<double, 7> &velocity, double acceleration, double jerk, double dt, bool align_phase=false)
{
    if (!(dt > 0.0) || !(acceleration > 0.0) || !(jerk > 0.0)) {
        throw std::invalid_argument("Positive smoothing time and limits required.");
    }
    ruckig::InputParameter<7> input;
    // Each joint obeys its own dynamic limit. With zero target derivatives, forcing a common
    // arrival time makes nearly stationary axes numerically ill-conditioned (Ruckig -111).
    // Task coordination remains in IK; the resulting combined path is checked before publication.
    input.synchronization = align_phase && goal ? ruckig::Synchronization::Phase : ruckig::Synchronization::TimeIfNecessary;
    input.current_position = current.position;
    input.current_velocity = current.velocity;
    input.current_acceleration = current.acceleration;
    // Suppress only sub-nanoradian numerical residue, not an operator-scale deadband.
    // Tiny terminal derivatives can otherwise make a subsequent zero-distance brake ill-conditioned.
    for (int i=0;i<7;++i) {
        if (std::abs(input.current_velocity[i])<1e-10) { input.current_velocity[i]=0.; }
        if (std::abs(input.current_acceleration[i])<1e-10) { input.current_acceleration[i]=0.; }
    }
    input.max_velocity = velocity;
    input.max_acceleration.fill(acceleration);
    input.max_jerk.fill(jerk);
    input.target_position = goal.value_or(current.position);
    input.target_velocity.fill(0.0);
    input.target_acceleration.fill(0.0);
    if (!goal) { input.control_interface = ruckig::ControlInterface::Velocity; }
    bool stationary=true;
    for (int i=0;i<7;++i) {
        stationary=stationary && std::abs(input.current_velocity[i])<1e-9 &&
            std::abs(input.current_acceleration[i])<1e-9 &&
            (!goal || std::abs((*goal)[i]-current.position[i])<1e-10);
    }
    if (stationary) {
        MotionState hold=current; hold.velocity.fill(0.);hold.acceleration.fill(0.);return hold;
    }
    ruckig::Ruckig<7> generator(dt);
    ruckig::Trajectory<7> trajectory;
    auto result = generator.calculate(input, trajectory);
    // At a change of direction the current derivatives can preclude a synchronized path.
    // Preserve the prior jerk-limited fallback and the caller's full segment checks.
    if (result < ruckig::Result::Working && align_phase && goal) {
        input.synchronization = ruckig::Synchronization::TimeIfNecessary;
        result = generator.calculate(input, trajectory);
    }
    if (result < ruckig::Result::Working) { throw std::runtime_error("No admissible smooth motion sample (" + std::to_string(static_cast<int>(result)) + ")."); }
    MotionState next;
    trajectory.at_time(dt, next.position, next.velocity, next.acceleration);
    return next;
}
} // namespace arm_v2_cat::vr
