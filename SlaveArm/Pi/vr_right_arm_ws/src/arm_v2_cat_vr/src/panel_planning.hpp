#pragma once

#include "standalone.hpp"
#include <arm_v2_cat_interfaces/action/move_arm.hpp>

namespace arm_v2_cat::panel
{
using MoveArm = arm_v2_cat_interfaces::action::MoveArm;
using right_arm::Joints;
using right_arm::Snapshot;

struct Outcome
{
    std::optional<right_arm::Plan> path;
    MoveArm::Result result;
};

Eigen::Isometry3d transform(const geometry_msgs::msg::Pose &pose, bool position_only = false);
geometry_msgs::msg::Pose pose_message(const Eigen::Isometry3d &pose);

Outcome solve(right_arm::Scene &scene, const YAML::Node &policy, const YAML::Node &runtime,
              const Snapshot &state, const YAML::Node &obstacles, const std::string &side,
              const MoveArm::Goal &goal, const std::function<void()> &check);
}
