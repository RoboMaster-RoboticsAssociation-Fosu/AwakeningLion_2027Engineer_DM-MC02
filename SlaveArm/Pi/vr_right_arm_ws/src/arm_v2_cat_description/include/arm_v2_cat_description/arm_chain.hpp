#pragma once
#include <algorithm>
#include <stdexcept>
#include <urdf/model.h>
#include <vector>
namespace arm_v2_cat
{
/** Extract only the base-to-tool0 arm; gripper branches remain in the collision model. */
inline std::vector<urdf::JointConstSharedPtr> arm_chain(
    const urdf::Model &model, const std::string &tip = "tool0", const std::string &base = "")
{
    auto link = model.getLink(tip);
    if (!link)
    {
        throw std::runtime_error("Robot is missing the fixed tool0 TCP.");
    }
    std::vector<urdf::JointConstSharedPtr> joints;
    while (link && link->name != base && link->parent_joint)
    {
        const auto joint = link->parent_joint;
        if (joint->type != urdf::Joint::FIXED)
        {
            joints.push_back(joint);
        }
        link = link->getParent();
    }
    std::reverse(joints.begin(), joints.end());
    if (joints.size() != 7)
    {
        throw std::runtime_error("The experiment requires seven arm joints.");
    }
    return joints;
}
} // namespace arm_v2_cat
