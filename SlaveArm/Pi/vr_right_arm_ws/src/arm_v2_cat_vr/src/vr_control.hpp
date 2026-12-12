#pragma once
#include <Eigen/Geometry>
#include <chrono>
#include <optional>

namespace arm_v2_cat::vr
{
using Clock = std::chrono::steady_clock;

/** System-key recognizer: long presses never leak into double-click handling.
 * Reacquisition seeds the current key state; an already-held key must be released
 * before it can trigger a command. Time comes from the admitted sample timestamp.
 */
class SystemGesture
{
  public:
    enum class Event { none, toggle, home };
    Event update(bool pressed, Clock::time_point time, std::chrono::milliseconds double_click,
                 std::chrono::milliseconds long_press)
    {
        if (!known_) {
            known_ = true;
            down_ = pressed;
            armed_ = !pressed;
            pressed_at_ = time;
            return Event::none;
        }
        if (!armed_) {
            if (!pressed) { armed_ = true; down_ = false; }
            return Event::none;
        }
        if (pressed && !down_) {
            down_ = true;
            long_fired_ = false;
            pressed_at_ = time;
        }
        if (pressed && !long_fired_ && time - pressed_at_ >= long_press) {
            long_fired_ = true;
            last_click_.reset();
            return Event::home;
        }
        if (!pressed && down_) {
            down_ = false;
            if (long_fired_ || time - pressed_at_ >= long_press) {
                last_click_.reset();
                const bool fire = !long_fired_;
                long_fired_ = false;
                return fire ? Event::home : Event::none;
            }
            if (last_click_ && time - *last_click_ <= double_click) {
                last_click_.reset();
                return Event::toggle;
            }
            last_click_ = time;
        }
        return Event::none;
    }
  private:
    bool known_ = false, down_ = false, armed_ = false, long_fired_ = false;
    Clock::time_point pressed_at_{};
    std::optional<Clock::time_point> last_click_;
};

/** Capture the controller's horizontal forward (-Z) as arm +X; gravity
 * remains OpenVR +Y -> arm +Z. A nearly vertical controller has no reliable
 * heading: reject projections shorter than 0.25 instead of amplifying noise.
 * This matrix is fixed for one calibration, independent of later hand turns.
 */
inline std::optional<Eigen::Matrix3d> heading_axes(const Eigen::Matrix3d &orientation)
{
    if (!orientation.allFinite()) { return std::nullopt; }
    Eigen::Vector3d forward = -orientation.col(2);
    forward.y() = 0.0;
    if (forward.norm() < 0.25) { return std::nullopt; }
    forward.normalize();
    const Eigen::Vector3d up = Eigen::Vector3d::UnitY();
    Eigen::Matrix3d axes;
    axes.row(0) = forward.transpose();
    axes.row(1) = up.cross(forward).transpose();
    axes.row(2) = up.transpose();
    return axes;
}

/** Apply 1:1 relative translation and an SO(3) rotation delta in the same
 * calibrated axes. The reference hand/tool poses are captured at return
 * completion; no Euler subtraction or continuously rotating movement axes.
 */
inline Eigen::Isometry3d relative_target(const Eigen::Isometry3d &hand,
                                         const Eigen::Isometry3d &hand_reference,
                                         const Eigen::Isometry3d &tool_reference,
                                         const Eigen::Matrix3d &axes)
{
    auto target = tool_reference;
    target.translation() += axes * (hand.translation() - hand_reference.translation());
    target.linear() = axes * hand.linear() * hand_reference.linear().transpose() *
                      axes.transpose() * tool_reference.linear();
    return target;
}
} // namespace arm_v2_cat::vr
