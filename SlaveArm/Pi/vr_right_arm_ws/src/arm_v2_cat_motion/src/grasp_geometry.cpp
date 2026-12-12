#include "grasp_geometry.hpp"
#include <cmath>
#include <stdexcept>

namespace arm_v2_cat
{
std::array<GraspCandidate, 2> build_grasps(
    const geometry_msgs::msg::Pose & object, double pitch,
    const Eigen::Vector3d & shoulder, const Eigen::Vector3d & plane_normal,
    double norm_epsilon, double approach_min_norm)
{
    const Eigen::Vector3d position(object.position.x, object.position.y, object.position.z);
    const auto & q = object.orientation;
    Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    if (!position.allFinite() || !shoulder.allFinite() || !plane_normal.allFinite() ||
        !std::isfinite(pitch) || !rotation.coeffs().allFinite() || rotation.norm() < norm_epsilon ||
        plane_normal.norm() < norm_epsilon) {
        throw std::invalid_argument("Invalid grasp geometry.");
    }
    const auto normal = plane_normal.normalized().eval();
    Eigen::Vector3d up = Eigen::Vector3d::UnitZ() - normal * normal.z();
    if (up.norm() < norm_epsilon) {
        throw std::invalid_argument("Pitch plane has no vertical reference.");
    }
    up.normalize();
    Eigen::Vector3d forward = normal.cross(up).normalized();
    if (forward.dot(position - shoulder) < 0.0) { forward = -forward; }
    const Eigen::Vector3d desired = std::cos(pitch) * forward + std::sin(pitch) * up;
    const Eigen::Vector3d axis = rotation.normalized() * Eigen::Vector3d::UnitZ();
    Eigen::Vector3d approach = desired - axis * axis.dot(desired);
    if (approach.norm() < approach_min_norm) {
        throw std::invalid_argument("Approach direction is parallel to the object axis.");
    }
    approach.normalize();
    std::array<GraspCandidate, 2> candidates;
    for (std::size_t index = 0; index < candidates.size(); ++index) {
        const int sign = index == 0 ? 1 : -1;
        Eigen::Matrix3d basis;
        // Tool X spans the jaws. Keep it across the cylinder so an upright
        // energy unit is clamped horizontally without changing its pose.
        basis.col(1) = sign * axis;
        basis.col(2) = approach;
        basis.col(0) = basis.col(1).cross(basis.col(2)).normalized();
        const Eigen::Quaterniond orientation(basis);
        auto & candidate = candidates[index];
        candidate.pose = object;
        candidate.pose.orientation.x = orientation.x();
        candidate.pose.orientation.y = orientation.y();
        candidate.pose.orientation.z = orientation.z();
        candidate.pose.orientation.w = orientation.w();
        candidate.approach = approach;
        candidate.sign = sign;
    }
    return candidates;
}
}
