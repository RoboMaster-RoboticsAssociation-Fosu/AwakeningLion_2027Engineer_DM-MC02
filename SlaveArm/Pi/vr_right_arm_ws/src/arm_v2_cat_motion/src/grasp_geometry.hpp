#pragma once
#include <array>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>

namespace arm_v2_cat
{
/** A side-grasp frame: tool X follows the object's undirected Z, tool Z approaches its centre. */
struct GraspCandidate
{
    geometry_msgs::msg::Pose pose;
    Eigen::Vector3d approach;
    int sign;
};

/** Pure geometry shared by planning and live IK; rejects undefined pitch-plane projections. */
std::array<GraspCandidate, 2> build_grasps(
    const geometry_msgs::msg::Pose & object, double pitch,
    const Eigen::Vector3d & shoulder, const Eigen::Vector3d & plane_normal,
    double norm_epsilon, double approach_min_norm);
}
