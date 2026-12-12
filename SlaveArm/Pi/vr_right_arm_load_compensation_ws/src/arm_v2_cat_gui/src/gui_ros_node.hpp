#include <arm_v2_cat_interfaces/msg/cartesian_target.hpp>
#pragma once
#ifdef ARM_VR_STANDALONE_UI
#include <arm_v2_cat_interfaces/srv/set_energy_target.hpp>
#else
#include <arm_v2_cat_moveit_config/energy_collision.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#endif
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>


#include <interactive_markers/interactive_marker_server.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <arm_v2_cat_interfaces/action/move_arm.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int64.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <urdf/model.h>

#include "robot_model.hpp"
#include "target_handle_geometry.hpp"
#ifdef ARM_VR_STANDALONE_UI
#include <arm_v2_cat_description/settings.hpp>
#else
#include <arm_v2_cat_moveit_config/settings.hpp>
#endif
#include <chrono>
#include <arm_v2_cat_interfaces/msg/direct_target.hpp>
#include <arm_v2_cat_interfaces/srv/select_direct_source.hpp>
#include <std_msgs/msg/empty.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <optional>
namespace arm_v2_cat
{
using MoveArm = arm_v2_cat_interfaces::action::MoveArm;
using MoveArmGoalHandle = rclcpp_action::ClientGoalHandle<MoveArm>;
using JointState = sensor_msgs::msg::JointState;
using RobotDescription = std_msgs::msg::String;
#ifdef ARM_VR_STANDALONE_UI
using EnergyService = arm_v2_cat_interfaces::srv::SetEnergyTarget;
using EnergySceneObject = EnergyService::Request;
inline constexpr auto energy_scene_endpoint = "/right_arm/set_energy_target";
#else
using EnergyService = moveit_msgs::srv::ApplyPlanningScene;
using EnergySceneObject = moveit_msgs::msg::CollisionObject;
inline constexpr auto energy_scene_endpoint = "/apply_planning_scene";
#endif

class GuiRosNode final : public rclcpp::Node
{
public:
    using StatusCallback = std::function<void(const std::string &)>;
    using FinishedCallback = std::function<void(
        rclcpp_action::ResultCode,
        const MoveArm::Result &)>;
    using JointStateCallback = std::function<void(const JointState::SharedPtr)>;
    using RobotModelCallback = std::function<void(const RobotModelInfo &)>;
    using DirectModeCallback = std::function<void(bool)>;
    using PoseTargetCallback =
        std::function<void(const std::string &, const std::array<double, 6> &)>;

    explicit GuiRosNode(
        JointStateCallback on_joint_state,
        RobotModelCallback on_robot_model,
        DirectModeCallback on_direct_mode,
        PoseTargetCallback on_pose_target,
        PoseTargetCallback on_energy_target,
        DirectModeCallback on_ready,
        DirectModeCallback on_plan,
        DirectModeCallback on_collision,
        StatusCallback on_source,
        StatusCallback on_status)
    : Node("arm_v2_cat_gui", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)),
      tf_buffer_(get_clock()),
      // Receive TF through the existing executor; no extra node or thread.
      tf_listener_(tf_buffer_, this, false),
      pose_target_server_("end_effector_target", this),
      energy_target_server_("energy_target", this),
      on_energy_target_(std::move(on_energy_target)),
      on_pose_target_(std::move(on_pose_target)),
      move_arm_client_(
          rclcpp_action::create_client<MoveArm>(this, "move_arm")),
      // JointStateBroadcaster publishes sensor data with sensor-data QoS.
      joint_state_subscription_(
          create_subscription<JointState>(
              "joint_states",
              rclcpp::SensorDataQoS().keep_last(1),
              [this,on_joint_state](JointState::SharedPtr message) {
                  measured_stamp_=rclcpp::Time(message->header.stamp).nanoseconds();
                  measured_arrival_=std::chrono::steady_clock::now();
                  on_joint_state(message);
              })),
      // robot_state_publisher retains this model for late-starting consumers.
      robot_description_subscription_(
          create_subscription<RobotDescription>(
              "robot_description",
              rclcpp::QoS(1).reliable().transient_local(),
              [this, on_robot_model](RobotDescription::SharedPtr message) {
                  try {
                      std::string prefix;
                       get_parameter_or("arm_prefix", prefix, std::string{});
                       on_robot_model(parse_robot_model(message->data, prefix));
                  } catch (const std::exception & error) {
                      RCLCPP_ERROR(
                          get_logger(),
                          "无法加载运行时机器人模型：%s",
                          error.what());

                      RobotModelInfo invalid_model;
                      invalid_model.error_message = error.what();
                      on_robot_model(invalid_model);
                  }
              })),
      direct_mode_subscription_(
          create_subscription<std_msgs::msg::Bool>(
              "direct_mode",
              rclcpp::QoS(1).reliable().transient_local(),
              [on_direct_mode](std_msgs::msg::Bool::SharedPtr message) {
                  on_direct_mode(message->data);
              })),
      set_direct_mode_client_(create_client<std_srvs::srv::SetBool>("set_direct_mode")),
      direct_targets_publisher_(create_publisher<arm_v2_cat_interfaces::msg::DirectTarget>("direct_joint_targets", 1))
    {
        const auto retained = rclcpp::QoS(1).reliable().transient_local();
#ifdef ARM_VR_STANDALONE_UI
        cargo_state_ = create_subscription<geometry_msgs::msg::PoseArray>("energy_state", 1,
            [this](const geometry_msgs::msg::PoseArray &msg) {
                if (msg.header.frame_id.empty()) { return; }
                if (msg.poses.empty()) { observed_unit_.reset(); return; }
                const auto &p = msg.poses.front();
                if (observed_unit_ && p == *observed_unit_) { return; }
                observed_unit_ = p;
                std::array<double, 6> fields{p.position.x, p.position.y, p.position.z};
                const auto &q = p.orientation;
                tf2::Matrix3x3(tf2::Quaternion(q.x,q.y,q.z,q.w)).getRPY(fields[3],fields[4],fields[5]);
                // The callback updates Qt and the optional interactive marker synchronously.
                reflecting_unit_ = true; on_energy_target_(msg.header.frame_id, fields); reflecting_unit_ = false;
            });
        panel_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
            "panel_pose_target", rclcpp::QoS(1).transient_local());
#endif
        takeover_pub_ = create_publisher<std_msgs::msg::Empty>("manual_takeover", 1);
        follow_publisher_ = create_publisher<arm_v2_cat_interfaces::msg::CartesianTarget>("live_tool_target", 1);
        source_client_ = create_client<arm_v2_cat_interfaces::srv::SelectDirectSource>("select_direct_source");
        collision_client_ = create_client<std_srvs::srv::SetBool>("set_collision_check");
        scene_client_ = create_client<EnergyService>(energy_scene_endpoint);
        energy_changed_pub_ = create_publisher<std_msgs::msg::Empty>("energy_target_changed", 1);
        ready_sub_ = create_subscription<std_msgs::msg::Bool>("control_ready", retained,
            [this, on_ready](std_msgs::msg::Bool::ConstSharedPtr msg) {
                ready_time_ = std::chrono::steady_clock::now();
                on_ready(msg->data);
            });
        plan_sub_ = create_subscription<std_msgs::msg::Bool>("plan_available", retained,
            [on_plan](std_msgs::msg::Bool::ConstSharedPtr msg) { on_plan(msg->data); });
        collision_sub_ = create_subscription<std_msgs::msg::Bool>("collision_check_enabled", retained,
            [on_collision](std_msgs::msg::Bool::ConstSharedPtr msg) { on_collision(msg->data); });
        source_sub_ = create_subscription<std_msgs::msg::String>("direct_source", retained,
            [on_source](std_msgs::msg::String::ConstSharedPtr msg) { on_source(msg->data); });
        // An optional display channel reports when joint feedback is available without motion permission.
        const auto observation_topic = get_parameter_or<std::string>("observation_topic", "");
        if (tool_only() || get_parameter_or<bool>("host_control_permission", false)) {
            if (get_parameter_or<bool>("pi_display",false)) {
                restored_sub_=create_subscription<geometry_msgs::msg::PoseStamped>("last_tool_request",1,
                    [this](const geometry_msgs::msg::PoseStamped &msg) {
                        restored_ = msg;
                    });
            }
            tool_permission_sub_=create_subscription<std_msgs::msg::UInt64>("tool_permission",1,
                [this](std_msgs::msg::UInt64::ConstSharedPtr m){
                    tool_permission_=m->data; permission_time_=std::chrono::steady_clock::now();
                });
        }
        if (!observation_topic.empty()) {
            observation_sub_ = create_subscription<std_msgs::msg::String>(observation_topic, 1,
                [this](std_msgs::msg::String::ConstSharedPtr msg) {
                    observation_time_ = std::chrono::steady_clock::now();
                    observation_text_ = msg->data;
                });
        }
        status_sub_ = create_subscription<std_msgs::msg::String>("direct_status", 1,
            [on_status](std_msgs::msg::String::ConstSharedPtr msg) { on_status(msg->data); });
    }

    /** Read the current tip pose from TF as XYZ (m) and roll/pitch/yaw (rad). */
    std::array<double, 6> read_tool_pose(
        const std::string & base_link,
        const std::string & tip_link) const
    {
        const auto transform =
            tf_buffer_.lookupTransform(base_link, tip_link, tf2::TimePointZero);
        const rclcpp::Time stamp(transform.header.stamp);
        const auto timeout_ms=config_.get<int>("common.feedback_timeout_ms");
        // Board TF and board joints share a clock. Freshness of that stream uses the local receipt clock.
        const bool stale=distributed_display()
            ? (std::chrono::steady_clock::now()-measured_arrival_ > std::chrono::milliseconds(timeout_ms) ||
               std::abs(measured_stamp_-stamp.nanoseconds()) > int64_t(timeout_ms)*1000000)
            : (now()-stamp).seconds()>timeout_ms/1000.;
        if (stale) {
            throw tf2::TransformException("Tool TF is stale.");
        }
        const auto & translation = transform.transform.translation;
        const auto & rotation = transform.transform.rotation;
        std::array<double, 6> pose{translation.x, translation.y, translation.z};
        tf2::Matrix3x3(tf2::Quaternion(
            rotation.x, rotation.y, rotation.z, rotation.w))
            .getRPY(pose[3], pose[4], pose[5]);
        return pose;
    }

    /** Own the RViz target; the window decides whether edits are previews or direct control. */
    void set_pose_target(const geometry_msgs::msg::PoseStamped & target, bool position_only, bool energy = false)
    {
        using Control = visualization_msgs::msg::InteractiveMarkerControl;
        using Feedback = visualization_msgs::msg::InteractiveMarkerFeedback;
        auto & server = energy ? energy_target_server_ : pose_target_server_;
        auto & retained_target = energy ? energy_target_ : pose_target_;
        retained_target = target;
#ifdef ARM_VR_STANDALONE_UI
        if (!energy) { panel_pose_pub_->publish(target); }
#endif
        const std::string name = energy ? "energy_target" : "end_effector_target";
        const bool controls_changed = !energy && position_only != pose_target_position_only_;
        if (!energy) { pose_target_position_only_ = position_only; }
        if (energy && !reflecting_unit_) { synchronize_energy_scene(target, true); }
        if (!server.empty() && !controls_changed) {
            server.setPose(name, target.pose, target.header);
            server.applyChanges();
            return;
        }

        visualization_msgs::msg::InteractiveMarker marker;
        marker.header = target.header;
        marker.name = name;
        marker.description.clear();
        marker.scale = config_.get<double>("gui.marker_scale_m");
        marker.pose = target.pose;

        Control visual;
        visual.always_visible = true;
        visualization_msgs::msg::Marker sphere;
        sphere.type = visualization_msgs::msg::Marker::SPHERE;
        sphere.pose.orientation.w = 1.0;
        sphere.scale.x = sphere.scale.y = sphere.scale.z = config_.get<double>("gui.target_sphere_m");
        const auto color = config_.get<std::vector<double>>(energy ? "energy.color_rgba" : "gui.target_color_rgba");
        if (color.size() != 4) { throw std::runtime_error("Marker color requires RGBA."); }
        sphere.color.r = color[0]; sphere.color.g = color[1];
        sphere.color.b = color[2]; sphere.color.a = color[3];
        if (energy) {
            sphere.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
            sphere.mesh_resource = config_.get<std::string>("energy.mesh_resource");
            sphere.scale.x = sphere.scale.y = sphere.scale.z = config_.get<double>("energy.mesh_scale");
        }
        visual.markers.push_back(sphere);
        marker.controls.push_back(visual);

        const std::array<tf2::Vector3, 3> axes{
            tf2::Vector3(1, 0, 0), tf2::Vector3(0, 1, 0), tf2::Vector3(0, 0, 1)};
        const std::array<std::string, 3> names{"x", "y", "z"};
        std::string arm_prefix;
        get_parameter_or("arm_prefix", arm_prefix, std::string{});
        for (std::size_t axis = 0; axis < axes.size(); ++axis) {
            // Both controls act along local X; keep their axes fixed in the target frame.
            const auto rotation = tf2::shortestArcQuat(tf2::Vector3(1, 0, 0), axes[axis]);
            for (const auto mode : {Control::MOVE_AXIS, Control::ROTATE_AXIS}) {
                if (position_only && mode == Control::ROTATE_AXIS) {
                    continue;
                }
                Control control;
                control.name = (mode == Control::MOVE_AXIS ? "move_" : "rotate_") + names[axis];
                control.orientation_mode = Control::FIXED;
                control.orientation.x = rotation.x();
                control.orientation.y = rotation.y();
                control.orientation.z = rotation.z();
                control.orientation.w = rotation.w();
                control.interaction_mode = mode;
                if (!arm_prefix.empty()) {
                    control.markers.push_back(make_target_handle(control, axis, marker.scale));
                }
                marker.controls.push_back(control);
            }
        }

        server.insert(marker, [this, energy, name](Feedback::ConstSharedPtr feedback) {
            auto & server = energy ? energy_target_server_ : pose_target_server_;
            auto & retained_target = energy ? energy_target_ : pose_target_;
            const auto & position = feedback->pose.position;
            // Translation-only feedback must preserve the retained RPY target.
            const auto & orientation = !energy && pose_target_position_only_ ?
                retained_target.pose.orientation : feedback->pose.orientation;
            tf2::Quaternion rotation(
                orientation.x, orientation.y, orientation.z, orientation.w);
            // Restore the last valid target if a stale frame or invalid pose arrives.
            if (feedback->header.frame_id != retained_target.header.frame_id ||
                !std::isfinite(position.x) || !std::isfinite(position.y) ||
                !std::isfinite(position.z) || !std::isfinite(rotation.length2()) ||
                rotation.length2() < config_.get<double>("geometry.norm_epsilon"))
            {
                server.setPose(name, retained_target.pose, retained_target.header);
                server.applyChanges();
                return;
            }
            std::array<double, 6> pose{position.x, position.y, position.z};
            tf2::Matrix3x3(rotation.normalized()).getRPY(pose[3], pose[4], pose[5]);
            (energy ? on_energy_target_ : on_pose_target_)(feedback->header.frame_id, pose);
        }, Feedback::POSE_UPDATE);
        server.applyChanges();
    }

    /** Hiding the object removes both its marker and scene obstacle. */
    void hide_energy_target()
    {
        if (energy_target_server_.empty()) { return; }
        energy_target_server_.clear();
        energy_target_server_.applyChanges();
        synchronize_energy_scene(energy_target_, false);
    }

    /** Scene updates coalesce while the asynchronous apply service is processing a drag. */
    void synchronize_energy_scene(const geometry_msgs::msg::PoseStamped & pose, bool enabled)
    {
#ifdef ARM_VR_STANDALONE_UI
        pending_object_ = EnergySceneObject{}.set__pose(pose).set__enabled(enabled);
#else
        pending_object_ = energy_collision_.object(pose, enabled);
#endif
        energy_changed_pub_->publish(std_msgs::msg::Empty{});
        flush_energy_scene();
    }

    /** Selection is confirmed before live IK may publish; joint drags can revoke it at any time. */
    void select_direct_source(const std::string & source, std::function<void(bool)> finished)
    {
        using Service = arm_v2_cat_interfaces::srv::SelectDirectSource;
        if (!source_client_->service_is_ready()) { finished(false); return; }
        auto req = std::make_shared<Service::Request>();
        req->source = source;
        source_client_->async_send_request(req,
            [finished](rclcpp::Client<Service>::SharedFuture future) {
                try { finished(future.get()->success); }
                catch (const std::exception &) { finished(false); }
            });
    }

    /** Explicit mock collision preference is owned by the final control node. */
    void set_collision_check(bool enabled, std::function<void(bool)> finished)
    {
        if (!collision_client_->service_is_ready()) { finished(false); return; }
        auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
        req->data = enabled;
        collision_client_->async_send_request(req,
            [finished](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
                try { finished(future.get()->success); }
                catch (const std::exception &) { finished(false); }
            });
    }

    bool distributed_display() const { return bool(restored_sub_); }
    std::optional<geometry_msgs::msg::PoseStamped> take_restored() {
        return std::exchange(restored_,std::nullopt);
    }
    bool tool_only() const { return get_parameter_or<bool>("tool_only", false); }
    bool uses_tool_permission() const { return static_cast<bool>(tool_permission_sub_); }
    uint64_t tool_permission() const {
        return std::chrono::steady_clock::now()-permission_time_ <
            std::chrono::milliseconds(config_.get<int>("common.connection_timeout_ms")) ? tool_permission_ : 0;
    }

    bool has_observation_channel() const { return static_cast<bool>(observation_sub_); }

    /** Return the current restriction supplied by the optional physical observer. */
    std::string observation_notice() const
    {
        if (!observation_sub_) { return {}; }
        if (std::chrono::steady_clock::now() - observation_time_ >
            std::chrono::milliseconds(config_.get<int>("common.connection_timeout_ms"))) {
            return "只读观测：实机状态消息已过期";
        }
        return observation_text_;
    }

    /** Check heartbeat, unanswered scene updates and stalled Actions without blocking Qt. */
    bool connection_fresh()
    {
        const auto now = std::chrono::steady_clock::now();
        if (scene_busy_ && now - scene_time_ > std::chrono::milliseconds(config_.get<int>("common.connection_timeout_ms"))) {
            scene_client_->remove_pending_request(scene_request_);
            scene_busy_ = false;
            // A timed-out snapshot must not disappear; a newer edit takes precedence.
            if (!pending_object_) { pending_object_ = sent_object_; }
        }
        flush_energy_scene();
        const bool fresh = now - ready_time_ < std::chrono::milliseconds(config_.get<int>("common.connection_timeout_ms"));
        if (goal_pending_ && ((!is_move_arm_server_available() && now - goal_time_ > std::chrono::milliseconds(config_.get<int>("common.connection_timeout_ms"))) ||
            now - goal_time_ > goal_timeout_)) {
            if (active_goal_) { move_arm_client_->async_cancel_goal(active_goal_); }
            active_goal_.reset();
            goal_pending_ = false;
            ++goal_generation_;
            auto finished = std::move(goal_finished_);
            finished(rclcpp_action::ResultCode::ABORTED,
                MoveArm::Result{}.set__message("连接中断或请求超时，请检查后台状态。"));
        }
        return fresh;
    }

    /** Publish the latest Cartesian edit; the follow worker owns solving and final joint output. */
    void send_follow_target(const geometry_msgs::msg::PoseStamped & pose, bool position_only, bool enabled = true,
        double position_tolerance_m = 0.0, double orientation_tolerance_rad = 0.0)
    {
        arm_v2_cat_interfaces::msg::CartesianTarget target;
        target.target = pose; target.target.header.stamp = now();
        target.position_only = position_only; target.enabled = enabled;
        target.position_tolerance_m = position_tolerance_m;
        target.orientation_tolerance_rad = orientation_tolerance_rad;
        follow_publisher_->publish(target);
    }

    /** Assemble a complete named target; the direct-control node owns validation. */
    void send_direct_joint_targets(
        const std::vector<std::string> & names,
        const std::vector<double> & positions,
        const std::string & source = "joint",
        const std::string & contact_link = {})
    {
        arm_v2_cat_interfaces::msg::DirectTarget command;
        command.source = source;
        command.contact_link = contact_link;
        auto & targets = command.joints;
        targets.header.stamp = now();
        targets.name = names;
        targets.position = positions;
        direct_targets_publisher_->publish(command);
    }

    bool is_move_arm_server_available() const
    {
        return move_arm_client_->action_server_is_ready();
    }

    /** Request a switch asynchronously; only /direct_mode confirms completion. */
    void request_direct_mode(bool enable, StatusCallback on_failure)
    {
        // Discard an unanswered request from the previous attempt before retrying.
        set_direct_mode_client_->prune_pending_requests();
        if (!set_direct_mode_client_->service_is_ready()) {
            on_failure("模式切换服务不可用。");
            return;
        }

        auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
        request->data = enable;
        set_direct_mode_client_->async_send_request(
            request,
            [on_failure](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
                try {
                    const auto response = future.get();
                    if (!response->success) {
                        on_failure(response->message);
                    }
                } catch (const std::exception & error) {
                    on_failure(error.what());
                }
            });
    }

    /**
     * Sends an already assembled goal and converts Action events into the
     * concise progress/result callbacks needed by the window.
     */
    void send_goal(
        const MoveArm::Goal & goal,
        StatusCallback on_status,
        FinishedCallback on_finished)
    {
        if (!is_move_arm_server_available()) {
            on_finished(rclcpp_action::ResultCode::ABORTED,
                MoveArm::Result{}.set__message("/move_arm Action 服务当前不可用。"));
            return;
        }

        const auto generation = ++goal_generation_;
        goal_time_ = std::chrono::steady_clock::now();
        goal_timeout_ = goal.goal_type == MoveArm::Goal::GOAL_COMPUTE_IK ||
            goal.goal_type == MoveArm::Goal::GOAL_GRASP_IK ?
            std::chrono::milliseconds(config_.get<int>("gui.ik_goal_timeout_ms")) : std::chrono::milliseconds(config_.get<int>("gui.motion_goal_timeout_ms"));
        goal_pending_ = true;
        cancel_when_accepted_ = false;
        goal_finished_ = on_finished;
        rclcpp_action::Client<MoveArm>::SendGoalOptions send_goal_options;

        send_goal_options.goal_response_callback =
            [this, on_status, on_finished, generation](const MoveArmGoalHandle::SharedPtr & goal_handle) {
                if (generation != goal_generation_) { return; }
                if (!goal_handle) {
                    goal_pending_ = false;
                    on_finished(rclcpp_action::ResultCode::ABORTED,
                        MoveArm::Result{}.set__message("请求被 /move_arm 拒绝。"));
                    return;
                }

                active_goal_ = goal_handle;
                on_status("请求已被 /move_arm 接受。");
                if (cancel_when_accepted_) {
                    move_arm_client_->async_cancel_goal(goal_handle);
                }
            };

        send_goal_options.feedback_callback =
            [this, on_status, generation](
                MoveArmGoalHandle::SharedPtr,
                const std::shared_ptr<const MoveArm::Feedback> feedback) {
                if (generation == goal_generation_) { on_status("进度：" + feedback->stage); }
            };

        send_goal_options.result_callback =
            [this, on_finished, generation](const MoveArmGoalHandle::WrappedResult & wrapped_result) {
                if (generation != goal_generation_) { return; }
                goal_pending_ = false;
                active_goal_.reset();
                if (!wrapped_result.result) {
                    on_finished(rclcpp_action::ResultCode::ABORTED,
                        MoveArm::Result{}.set__message("Action 未返回有效结果。"));
                    return;
                }

                const auto code =
                    wrapped_result.code == rclcpp_action::ResultCode::SUCCEEDED &&
                    !wrapped_result.result->success ?
                    rclcpp_action::ResultCode::ABORTED : wrapped_result.code;

                on_finished(code, *wrapped_result.result);
            };

        move_arm_client_->async_send_goal(goal, send_goal_options);
    }

    /** Request cancellation; acknowledgement does not yet mean execution has stopped. */
    void cancel_motion(std::function<void(bool, const std::string &)> on_response)
    {
#ifdef ARM_VR_STANDALONE_UI
        // The native action server brakes on cancellation. An immediate
        // takeover would abort the goal before ROS acknowledges CancelGoal.
        if (!active_goal_ && !goal_pending_) { takeover_pub_->publish(std_msgs::msg::Empty{}); }
#else
        takeover_pub_->publish(std_msgs::msg::Empty{});
#endif
        if (!active_goal_) {
            if (goal_pending_) {
                // Cancellation can precede goal acknowledgement; send it as soon as the handle arrives.
                cancel_when_accepted_ = true;
                on_response(true, "等待请求确认后立即停止……");
            } else {
                on_response(false, "当前没有可停止的执行请求。");
            }
            return;
        }
        move_arm_client_->async_cancel_goal(
            active_goal_,
            [on_response](rclcpp_action::Client<MoveArm>::CancelResponse::SharedPtr response) {
                const bool accepted = !response->goals_canceling.empty();
                on_response(
                    accepted, accepted ? "正在停止执行……" : "停止请求未被接受。");
            });
    }

    /** Keep the ROS executor alive during close until a pending request reaches a terminal result. */
    bool shutdown_pending() const
    {
        return goal_pending_ || static_cast<bool>(active_goal_);
    }

private:
#ifdef ARM_VR_STANDALONE_UI
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr panel_pose_pub_;
#endif
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr takeover_pub_;
    /** Apply one latest scene snapshot; failed requests are retried with the newest pose. */
    void flush_energy_scene()
    {
        if (scene_busy_ || !pending_object_ || !scene_client_->service_is_ready()) { return; }
        auto req = std::make_shared<EnergyService::Request>();
#ifdef ARM_VR_STANDALONE_UI
        *req = *pending_object_;
#else
        req->scene.is_diff = true;
        req->scene.world.collision_objects.push_back(*pending_object_);
#endif
        const auto object = *pending_object_;
        sent_object_ = object;
        pending_object_.reset();
        scene_busy_ = true;
        scene_time_ = std::chrono::steady_clock::now();
        auto future = scene_client_->async_send_request(req,
            [this, object](rclcpp::Client<EnergyService>::SharedFuture response) {
                scene_busy_ = false;
                try {
                    if (!response.get()->success && !pending_object_) { pending_object_ = object; }
                } catch (const std::exception &) {
                    if (!pending_object_) { pending_object_ = object; }
                }
                flush_energy_scene();
            });
        scene_request_ = future.request_id;
    }

    Settings config_{"runtime.yaml"};
#ifndef ARM_VR_STANDALONE_UI
    EnergyCollision energy_collision_{config_};
#endif
    MoveArmGoalHandle::SharedPtr active_goal_;
    std::uint64_t goal_generation_{0};
    rclcpp::Publisher<arm_v2_cat_interfaces::msg::CartesianTarget>::SharedPtr follow_publisher_;
    bool goal_pending_{false}, scene_busy_{false}, cancel_when_accepted_{false};
    FinishedCallback goal_finished_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr restored_sub_;
    std::optional<geometry_msgs::msg::PoseStamped> restored_;
    int64_t measured_stamp_=0;
    std::chrono::steady_clock::time_point measured_arrival_{};
    uint64_t tool_permission_=0;
    std::chrono::steady_clock::time_point permission_time_{};
    rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr tool_permission_sub_;
    std::string observation_text_;
    std::chrono::steady_clock::time_point observation_time_{};
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr observation_sub_;
    std::chrono::steady_clock::time_point goal_time_{}, ready_time_{}, scene_time_{};
    std::chrono::milliseconds goal_timeout_{};
    int64_t scene_request_{0};
    std::optional<EnergySceneObject> pending_object_, sent_object_;
    geometry_msgs::msg::PoseStamped energy_target_;
    interactive_markers::InteractiveMarkerServer energy_target_server_;
    PoseTargetCallback on_energy_target_;
    rclcpp::Client<arm_v2_cat_interfaces::srv::SelectDirectSource>::SharedPtr source_client_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr collision_client_;
    rclcpp::Client<EnergyService>::SharedPtr scene_client_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr energy_changed_pub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_, plan_sub_, collision_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr source_sub_, status_sub_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    interactive_markers::InteractiveMarkerServer pose_target_server_;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr cargo_state_;
    std::optional<geometry_msgs::msg::Pose> observed_unit_;
    bool reflecting_unit_ = false;
    geometry_msgs::msg::PoseStamped pose_target_;
    bool pose_target_position_only_{false};
    PoseTargetCallback on_pose_target_;
    rclcpp_action::Client<MoveArm>::SharedPtr move_arm_client_;
    rclcpp::Subscription<JointState>::SharedPtr joint_state_subscription_;
    rclcpp::Subscription<RobotDescription>::SharedPtr robot_description_subscription_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr direct_mode_subscription_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr set_direct_mode_client_;
    rclcpp::Publisher<arm_v2_cat_interfaces::msg::DirectTarget>::SharedPtr direct_targets_publisher_;
};

}
