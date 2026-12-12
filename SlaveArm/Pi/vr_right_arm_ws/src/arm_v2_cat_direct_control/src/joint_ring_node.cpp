#include <arm_v2_cat_description/arm_chain.hpp>
#include <arm_v2_cat_interfaces/msg/direct_target.hpp>
#ifdef ARM_VR_STANDALONE_UI
#include <arm_v2_cat_description/settings.hpp>
#else
#include <arm_v2_cat_moveit_config/settings.hpp>
#endif
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <interactive_markers/interactive_marker_server.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <urdf/model.h>

using JointState = sensor_msgs::msg::JointState;
using Feedback = visualization_msgs::msg::InteractiveMarkerFeedback;
using Control = visualization_msgs::msg::InteractiveMarkerControl;

/** Displays URDF joint rings in direct mode and translates drags to named targets. */
class JointRingNode final : public rclcpp::Node
{
public:
    JointRingNode()
    : Node("arm_v2_cat_joint_rings", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)), server_("direct_joint_rings", this)
    {
        targets_publisher_ = create_publisher<arm_v2_cat_interfaces::msg::DirectTarget>("direct_joint_targets", 1);
        description_subscription_ = create_subscription<std_msgs::msg::String>(
            "robot_description", rclcpp::QoS(1).reliable().transient_local(),
            [this](std_msgs::msg::String::ConstSharedPtr message) {
                load_model(message->data);
            });
        state_subscription_ = create_subscription<JointState>(
            "joint_states", rclcpp::SensorDataQoS().keep_last(1),
            [this](JointState::ConstSharedPtr message) {
                update_joint_state(*message);
            });
        mode_subscription_ = create_subscription<std_msgs::msg::Bool>(
            "direct_mode", rclcpp::QoS(1).reliable().transient_local(),
            [this](std_msgs::msg::Bool::ConstSharedPtr message) {
                // Retained readiness heartbeats can repeat the same mode during a drag.
                if (direct_mode_active_ == message->data) { return; }
                direct_mode_active_ = message->data;
                dragged_joint_.clear();
                update_markers();
            });
        // Coalesce feedback and state updates below RViz's rendering rate.
        marker_update_timer_ = create_wall_timer(std::chrono::milliseconds(config_.get<int>("rings.update_ms")), [this]() {
            update_markers();
        });
    }

private:
    interactive_markers::InteractiveMarkerServer server_;
    // Keep the parser alive until every retained joint pointer is released.
    arm_v2_cat::Settings config_{"runtime.yaml"};
    urdf::Model model_;
    std::vector<urdf::JointConstSharedPtr> joints_;
    JointState current_state_;
    bool has_joint_state_{false};
    bool direct_mode_active_{false};
    std::string dragged_joint_;
    double dragged_position_{0.0};
    std::chrono::steady_clock::time_point state_time_{};
    rclcpp::Publisher<arm_v2_cat_interfaces::msg::DirectTarget>::SharedPtr targets_publisher_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_subscription_;
    rclcpp::Subscription<JointState>::SharedPtr state_subscription_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mode_subscription_;
    rclcpp::TimerBase::SharedPtr marker_update_timer_;

    /** Keep the runtime description as the sole source of names, axes and limits. */
    void load_model(const std::string & xml)
    {
        if (direct_mode_active_ && !joints_.empty()) {
            return;
        }
        if (!model_.initString(xml) || !model_.getRoot()) {
            RCLCPP_ERROR(get_logger(), "Cannot create joint rings: invalid robot_description.");
            return;
        }
        std::vector<urdf::JointConstSharedPtr> joints;
        std::string prefix;
        get_parameter_or("arm_prefix", prefix, std::string{});
        joints = arm_v2_cat::arm_chain(model_, prefix + "tool0", prefix + "base_link");
        for (const auto & joint : joints) {
            if ((joint->type != urdf::Joint::REVOLUTE &&
                joint->type != urdf::Joint::CONTINUOUS) ||
                joint->axis.x * joint->axis.x + joint->axis.y * joint->axis.y +
                joint->axis.z * joint->axis.z < config_.get<double>("geometry.norm_epsilon"))
            {
                RCLCPP_ERROR(get_logger(), "Joint rings require rotational joints with valid axes.");
                return;
            }
        }
        server_.clear();
        server_.applyChanges();
        joints_ = std::move(joints);
        current_state_.name.clear();
        current_state_.position.clear();
        for (const auto & joint : joints_) {
            current_state_.name.push_back(joint->name);
        }
        has_joint_state_ = false;
        dragged_joint_.clear();
        RCLCPP_INFO(get_logger(), "Loaded %zu rotational joint rings.", joints_.size());
    }

    /** Update all rings from a complete named state, leaving the dragged ring alone. */
    void update_joint_state(const JointState & state)
    {
        if (joints_.empty() || state.name.size() != state.position.size()) {
            return;
        }
        std::vector<double> positions;
        positions.reserve(joints_.size());
        for (const auto & name : current_state_.name) {
            const auto found = std::find(state.name.begin(), state.name.end(), name);
            if (found == state.name.end()) {
                return;
            }
            const auto index = static_cast<std::size_t>(found - state.name.begin());
            if (!std::isfinite(state.position[index])) {
                return;
            }
            positions.push_back(state.position[index]);
        }
        current_state_.position = std::move(positions);
        has_joint_state_ = true;
        state_time_ = std::chrono::steady_clock::now();
    }

    /** Express a joint's origin and rotation in its parent link frame. */
    geometry_msgs::msg::Pose joint_pose(std::size_t index, double position) const
    {
        const auto & joint = *joints_[index];
        const auto & origin = joint.parent_to_joint_origin_transform;
        const tf2::Quaternion rotation(
            origin.rotation.x, origin.rotation.y, origin.rotation.z, origin.rotation.w);
        const tf2::Quaternion motion(
            tf2::Vector3(joint.axis.x, joint.axis.y, joint.axis.z).normalized(), position);
        geometry_msgs::msg::Pose pose;
        pose.position.x = origin.position.x;
        pose.position.y = origin.position.y;
        pose.position.z = origin.position.z;
        pose.orientation = tf2::toMsg(rotation * motion);
        return pose;
    }

    /** Insert rotation controls only after direct mode and full feedback are available. */
    void update_markers()
    {
        if (!direct_mode_active_ || !has_joint_state_ ||
            std::chrono::steady_clock::now() - state_time_ > std::chrono::milliseconds(config_.get<int>("common.feedback_timeout_ms"))) {
            if (!server_.empty()) {
                server_.clear();
                server_.applyChanges();
            }
            return;
        }
        const bool create = server_.empty();
        for (std::size_t index = 0; index < joints_.size(); ++index) {
            const auto & joint = *joints_[index];
            if (joint.name == dragged_joint_) {
                continue;
            }
            const auto pose = joint_pose(index, current_state_.position[index]);
            if (!create) {
                visualization_msgs::msg::InteractiveMarker marker;
                // Unchanged joint states must not create another update message.
                if (server_.get(joint.name, marker) && marker.pose != pose) {
                    server_.setPose(joint.name, pose);
                }
                continue;
            }
            visualization_msgs::msg::InteractiveMarker marker;
            marker.header.frame_id = joint.parent_link_name;
            marker.name = joint.name;
            marker.description.clear();
            marker.scale = config_.get<double>("rings.scale_m");
            marker.pose = pose;
            Control control;
            control.name = "rotate_joint";
            control.interaction_mode = Control::ROTATE_AXIS;
            control.always_visible = true;
            // RViz rotates around control X; align it with the URDF joint axis.
            control.orientation = tf2::toMsg(tf2::shortestArcQuat(
                tf2::Vector3(1, 0, 0),
                tf2::Vector3(joint.axis.x, joint.axis.y, joint.axis.z).normalized()));
            marker.controls.push_back(control);
            server_.insert(marker, [this, index](Feedback::ConstSharedPtr feedback) {
                handle_drag(index, *feedback);
            });
        }
        server_.applyChanges();
    }

    /** Convert single-axis rotation feedback to a bounded, unwrapped joint angle. */
    void handle_drag(std::size_t index, const Feedback & feedback)
    {
        if (!direct_mode_active_ || !has_joint_state_ ||
            std::chrono::steady_clock::now() - state_time_ > std::chrono::milliseconds(config_.get<int>("common.feedback_timeout_ms"))) {
            return;
        }
        const auto & joint = *joints_[index];
        if (feedback.header.frame_id != joint.parent_link_name) {
            return;
        }
        if (feedback.event_type == Feedback::MOUSE_DOWN) {
            dragged_joint_ = joint.name;
            dragged_position_ = current_state_.position[index];
            return;
        }
        if (dragged_joint_ != joint.name ||
            (feedback.event_type != Feedback::POSE_UPDATE &&
            feedback.event_type != Feedback::MOUSE_UP))
        {
            return;
        }
        tf2::Quaternion orientation;
        tf2::fromMsg(feedback.pose.orientation, orientation);
        if (!std::isfinite(orientation.length2()) || orientation.length2() < config_.get<double>("geometry.norm_epsilon")) {
            return;
        }
        const auto & rotation = joint.parent_to_joint_origin_transform.rotation;
        const tf2::Quaternion origin(rotation.x, rotation.y, rotation.z, rotation.w);
        const auto relative = origin.inverse() * orientation.normalized();
        const auto axis = tf2::Vector3(joint.axis.x, joint.axis.y, joint.axis.z).normalized();
        const double angle = 2.0 * std::atan2(
            tf2::Vector3(relative.x(), relative.y(), relative.z()).dot(axis), relative.w());
        // Choose the nearest equivalent angle, so crossing +/-pi stays continuous.
        dragged_position_ += std::remainder(angle - dragged_position_, 2.0 * std::acos(-1.0));
        if (joint.type == urdf::Joint::REVOLUTE && joint.limits) {
            dragged_position_ = std::clamp(
                dragged_position_, joint.limits->lower, joint.limits->upper);
        }
        auto targets = current_state_;
        targets.header.stamp = now();
        targets.position[index] = dragged_position_;
        arm_v2_cat_interfaces::msg::DirectTarget command;
        command.source = "joint";
        command.joints = targets;
        targets_publisher_->publish(command);
        // Also correct the visible pose when a drag reaches the joint limit.
        server_.setPose(joint.name, joint_pose(index, dragged_position_));
        if (feedback.event_type == Feedback::MOUSE_UP) {
            dragged_joint_.clear();
        }
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<JointRingNode>());
    rclcpp::shutdown();
    return 0;
}
