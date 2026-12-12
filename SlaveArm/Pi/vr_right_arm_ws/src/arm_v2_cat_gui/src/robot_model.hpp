#pragma once
#include <memory>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <urdf/model.h>
#include <arm_v2_cat_description/arm_chain.hpp>
#ifdef ARM_VR_STANDALONE_UI
#include <arm_v2_cat_description/settings.hpp>
#else
#include <arm_v2_cat_moveit_config/settings.hpp>
#endif
namespace arm_v2_cat
{
/** Runtime physical facts copied from the shared robot_description. */
struct RobotModelInfo
{
    std::vector<std::string> joint_names;
    std::string base_link;
    std::string tip_link;
    std::vector<std::pair<double, double>> joint_limits;
    std::string error_message;
};

/** Identify a single-axis joint before exposing it as a control input. */
inline bool is_single_axis_movable_joint(const urdf::Joint & joint)
{
    return joint.type == urdf::Joint::REVOLUTE ||
           joint.type == urdf::Joint::CONTINUOUS ||
           joint.type == urdf::Joint::PRISMATIC;
}

/**
 * Extract the serial arm chain represented by the expanded URDF.
 *
 * Fixed joints remain part of the link traversal so that a fixed tool offset
 * is included when finding the tip link, but they do not occupy an Action slot.
 */
inline RobotModelInfo parse_robot_model(const std::string & robot_description, const std::string &prefix = "")
{
    const Settings config("runtime.yaml");
    urdf::Model model;

    if (!model.initString(robot_description)) {
        throw std::runtime_error("无法解析 /robot_description 中的 URDF XML。");
    }

    RobotModelInfo robot_model;
    robot_model.base_link = prefix + "base_link";
    robot_model.tip_link = prefix + "tool0";
    for (const auto & joint : arm_chain(model, robot_model.tip_link, robot_model.base_link)) {
        robot_model.joint_names.push_back(joint->name);
        const bool continuous = joint->type == urdf::Joint::CONTINUOUS;
        robot_model.joint_limits.emplace_back(continuous ? -std::numeric_limits<double>::infinity() : joint->limits->lower,
                                             continuous ? std::numeric_limits<double>::infinity() : joint->limits->upper);
    }
    return robot_model;
}

}
