/** Feedback-driven right-arm actuator owner with an optional VR TCP input.
 * The planner, collision scene and trajectory execution use local C++ libraries.
 */
#include "standalone.hpp"
#include "vr_control.hpp"
#include "motion_smoothing.hpp"
#include "panel_planning.hpp"
#include <arm_v2_cat_interfaces/msg/direct_target.hpp>
#include <arm_v2_cat_interfaces/msg/cartesian_target.hpp>
#include <arm_v2_cat_interfaces/srv/select_direct_source.hpp>
#include <arm_v2_cat_interfaces/srv/set_energy_target.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <urdf_parser/urdf_parser.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <joint_trajectory_controller/trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>
#include <QDateTime>
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <future>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

namespace arm_v2_cat
{
namespace geo = geometric;
using right_arm::Joints;
using right_arm::Snapshot;
using Clock = vr::Clock;
using ListControllers = controller_manager_msgs::srv::ListControllers;
using MoveArm = panel::MoveArm;
using PanelGoal = rclcpp_action::ServerGoalHandle<MoveArm>;
using DirectTarget = arm_v2_cat_interfaces::msg::DirectTarget;
using CartesianTarget = arm_v2_cat_interfaces::msg::CartesianTarget;
using SelectSource = arm_v2_cat_interfaces::srv::SelectDirectSource;
using SetEnergy = arm_v2_cat_interfaces::srv::SetEnergyTarget;
using SetBool = std_srvs::srv::SetBool;

/** Load only the settings used by this coordinator. */
class Settings
{
public:
    explicit Settings(const std::filesystem::path &file) : values_(YAML::LoadFile(file.string())) {}
    template<class T> T get(const std::string &path) const
    {
        const auto split = path.find('.');
        return split == std::string::npos ? values_[path].as<T>() :
            values_[path.substr(0, split)][path.substr(split + 1)].as<T>();
    }
private:
    YAML::Node values_;
};

class RightArm final : public rclcpp::Node
{
public:
    RightArm() : Node("vr_right_arm")
    {
        const auto generated = YAML::LoadFile((share_ / "config/controllers.yaml").string());
        names_ = generated["right_joint_position_controller"]["ros__parameters"]["joints"].as<std::vector<std::string>>();
        if (names_.size() != kJointCount ||
            std::set<std::string>(names_.begin(), names_.end()).size() != kJointCount) {
            throw std::runtime_error("Expected a unique order for the seven right-arm joints and two fingers");
        }
        actual_.resize(names_.size());
        for (const auto &name : names_) {
            const auto joint = scene_.robot().getJoint(name);
            if (!joint || !joint->limits || joint->limits->velocity <= 0.0) {
                throw std::runtime_error("Missing joint limits: " + name);
            }
            velocity_.push_back(joint->limits->velocity);
        }
        const auto initial = scene_.initial();
        for (int index = 0; index < kArmCount; ++index) {
            auto &a = arms_[index];
            a.side = "right";
            a.prefix = a.side + "_";
            a.chain = std::make_unique<geo::Chain>(scene_.robot(), a.prefix + "tool0", a.prefix + "base_link");
            a.worker_scene = std::make_shared<right_arm::Scene>(share_ / "model");
            for (std::size_t i = 0; i < a.indices.size(); ++i) {
                a.indices[i] = joint_index(a.chain->names()[i]);
                a.initial[i] = initial.at(a.chain->names()[i]);
            }
            a.fingers = {joint_index(a.prefix + "link_009_1_joint"), joint_index(a.prefix + "link_009_2_joint")};
            for (auto link = scene_.robot().getLink(a.prefix + "base_link"); link->parent_joint; link = link->getParent()) {
                const auto &joint = *link->parent_joint;
                if (joint.type != urdf::Joint::FIXED) { throw std::runtime_error("Arm base must be fixed"); }
                const auto &p = joint.parent_to_joint_origin_transform;
                Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
                transform.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
                transform.linear() = Eigen::Quaterniond(p.rotation.w, p.rotation.x, p.rotation.y, p.rotation.z)
                    .normalized().toRotationMatrix();
                a.base = transform * a.base;
            }
        }
        external_ = declare_parameter("external_control", false);
        speed_scale_ = declare_parameter("external_speed_scale", 1.0);
        if (!std::isfinite(speed_scale_) || speed_scale_ <= 0.0 || speed_scale_ > 1.0) {
            throw std::invalid_argument("External speed scale must be in (0, 1].");
        }
        tool_only_ = declare_parameter("tool_only",false);
        impedance_ = declare_parameter("impedance_simulation", false);
        if (impedance_ && external_) { throw std::invalid_argument("Choose one actuator owner"); }
        if (!external_) {
            grip_input_ = create_subscription<std_msgs::msg::Float64>("/right/gripper_opening", 1,
                [this](const std_msgs::msg::Float64 &cmd) {
                    if (std::isfinite(cmd.data) && cmd.data >= 0. && cmd.data <= 1.) { grip_goal_ = cmd.data; }
                });
        }
        if (impedance_) {
            simulation_out_ = create_publisher<trajectory_msgs::msg::JointTrajectoryPoint>("/right/impedance_reference", 1);
            support_out_ = create_publisher<std_msgs::msg::Float64>("/right/energy_support_z", rclcpp::QoS(1).transient_local());
            energy_out_ = create_publisher<geometry_msgs::msg::PoseArray>("/right/energy_state", 1);
        }
        if (external_) {
            trajectory_output_ = create_publisher<trajectory_msgs::msg::JointTrajectoryPoint>("/right_arm/joint_reference", 5);
            external_status_ = create_subscription<std_msgs::msg::UInt8>("/right_arm/transport_ready", 5,
                [this](std_msgs::msg::UInt8::ConstSharedPtr msg) {
                    controllers_ready_ = (msg->data & 1U) != 0;
                    external_still_ = (msg->data & 2U) != 0;
                    controller_time_ = Clock::now();
                    if (!controllers_ready_) { tick(false); }
                });
            held_feedback_ = create_subscription<sensor_msgs::msg::JointState>("/right_arm/held_joint_targets",
                rclcpp::SensorDataQoS().keep_last(1), [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
                    const auto &arm = arms_.front();
                    held_position_.reset();
                    if (msg->name.size() != arm.indices.size() || msg->position.size() != arm.indices.size()) { return; }
                    Joints held;
                    for (std::size_t i = 0; i < arm.indices.size(); ++i) {
                        if (msg->name[i] != arm.chain->names()[i] || !std::isfinite(msg->position[i])) { return; }
                        held[i] = msg->position[i];
                    }
                    held_position_ = held;
                    held_at_ = Clock::now();
                });
        } else if (!impedance_) {
            output_ = create_publisher<std_msgs::msg::Float64MultiArray>("/right_joint_position_controller/commands", 1);
        }
        status_ = create_publisher<std_msgs::msg::String>("/right_arm/status", 1);
        preview_ = create_publisher<visualization_msgs::msg::MarkerArray>("/right_arm/preview_targets", 1);
        paths_ = create_publisher<visualization_msgs::msg::MarkerArray>("/right_arm/planned_paths",
            rclcpp::QoS(1).transient_local());
        ghost_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/right_arm/planned_robot", 1);
        description_sub_ = create_subscription<std_msgs::msg::String>("/robot_description",
            rclcpp::QoS(1).transient_local(), [this](std_msgs::msg::String::ConstSharedPtr msg) {
                auto robot = urdf::parseURDF(msg->data);
                if (!robot) { return; }
                visuals_.clear();
                for (const auto &[name, link] : robot->links_) {
                    if (name.find("right_") != 0) { continue; }
                    for (const auto &visual : link->visual_array) {
                        if (visual->geometry->type != urdf::Geometry::MESH) { continue; }
                        const auto &mesh = static_cast<const urdf::Mesh &>(*visual->geometry);
                        const auto &origin = visual->origin;
                        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
                        pose.translation() = Eigen::Vector3d(origin.position.x, origin.position.y, origin.position.z);
                        pose.linear() = Eigen::Quaterniond(origin.rotation.w, origin.rotation.x,
                            origin.rotation.y, origin.rotation.z).normalized().toRotationMatrix();
                        visuals_.push_back({name, mesh.filename, mesh.scale, pose});
                    }
                }
            });
        ghost_timer_ = create_wall_timer(std::chrono::milliseconds(40), [this]() { publish_ghost(); });
        energy_service_ = create_service<SetEnergy>("/right_arm/set_energy_target",
            [this](SetEnergy::Request::SharedPtr req, SetEnergy::Response::SharedPtr res) {
                try {
                    std::optional<Eigen::Isometry3d> pose;
                    if (impedance_ && cargo_offset_ && req->enabled) {
                        throw std::invalid_argument("夹持中，请先放下能量单元再移动场景目标。");
                    }
                    if (req->enabled) { pose = target_in_world(req->pose); }
                    update_energy(pose);
                    res->success = true;
                } catch (const std::exception &e) {
                    RCLCPP_WARN(get_logger(), "Energy target rejected: %s", e.what());
                }
            });
        for (int index = 0; index < kArmCount; ++index) { setup_panel(index); }
        feedback_ = create_subscription<sensor_msgs::msg::JointState>("/joint_states",
            rclcpp::SensorDataQoS().keep_last(1), [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
                if (msg->name.size() != msg->position.size()) { return; }
                for (std::size_t i = 0; i < names_.size(); ++i) {
                    const auto it = std::find(msg->name.begin(), msg->name.end(), names_[i]);
                    if (it == msg->name.end() || !std::isfinite(msg->position[it - msg->name.begin()])) { return; }
                    feedback_buffer_[i] = msg->position[it - msg->name.begin()];
                }
                std::copy(feedback_buffer_.begin(), feedback_buffer_.end(), actual_.begin());
                const auto sampled_at = Clock::now();
                if (impedance_ && feedback_valid_ && sampled_at - feedback_time_ > std::chrono::milliseconds(200)) {
                    detach(0, "仿真反馈中断，保持当前姿态。", false);
                    grip_goal_.reset();
                }
                feedback_time_ = sampled_at;
                feedback_valid_ = true;
                tick(true);
            });
        if (!external_ && !impedance_) { controller_client_ = create_client<ListControllers>("/controller_manager/list_controllers"); }
        obstacles_sub_ = create_subscription<std_msgs::msg::String>("/right_arm/collision_objects", 1,
            [this](std_msgs::msg::String::ConstSharedPtr msg) {
                try {
                    const auto objects = YAML::Load(msg->data);
                    if (!objects.IsSequence()) { throw std::invalid_argument("Expected an obstacle list"); }
                    scene_.set_obstacles(objects);
                    obstacles_ = objects;
                    invalidate_panel_paths();
                    for (int index = 0; index < kArmCount; ++index) {
                        auto &a = arms_[index];
                        if (a.homing && !a.execution) { detach(index, "碰撞场景已更新，请重新规划。", false); }
                    }
                } catch (const std::exception &e) {
                    RCLCPP_WARN(get_logger(), "Collision object update rejected: %s", e.what());
                }
            });
        if (declare_parameter("enable_vr_tcp", false)) { open_listener(); }
        last_tick_ = Clock::now();
        heartbeat_ = create_wall_timer(std::chrono::milliseconds(runtime_.get<int>("direct.heartbeat_ms")),
                                       [this]() { heartbeat(); });
    }

    ~RightArm() override
    {
        for (auto &a : arms_) {
            if (a.cancel) { a.cancel->store(true); }
        }
        if (peer_ >= 0) { ::close(peer_); }
        if (listener_ >= 0) { ::close(listener_); }
    }

private:
    static constexpr int kArmCount = 1;
    static constexpr std::size_t kJointCount = 9;

    struct Hand {
        bool connected = false, pose_valid = false, input_valid = false;
        bool system_available = false, system_pressed = false;
        bool grip_pressed = false, menu_pressed = false;
        double trigger = 0.0;
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        Clock::time_point sampled{};
    };
    struct Reference { Eigen::Isometry3d hand, tool; Eigen::Matrix3d axes; };
    struct Execution {
        std::unique_ptr<joint_trajectory_controller::Trajectory> trajectory;
        rclcpp::Time origin;
        Joints endpoint;
        double elapsed = 0.0, duration = 0.0;
        double contact_from = std::numeric_limits<double>::infinity();
        Clock::time_point admitted = Clock::now();
    };
    struct WorkResult {
        std::optional<right_arm::Plan> plan;
        std::optional<panel::Outcome> panel_outcome;
        std::optional<Joints> target;
        Joints increment = Joints::Zero();
        bool collision = false;
        std::string error;
    };
    struct Arm {
        std::string side, prefix, error;
        std::array<std::size_t, 7> indices{};
        std::array<std::size_t, 2> fingers{};
        std::optional<std::array<double, 2>> frozen_fingers;
        Hand hand;
        vr::SystemGesture gesture;
        std::optional<Reference> reference;
        bool follow = false, homing = false, home_requested = false, menu_motion = false;
        bool grip_armed = false, grip_down = false, menu_armed = false, menu_down = false;
        bool collision_latched = false, solver_collision = false, motion_initialized = false;
        bool planning_started = false, planning_work = false, panel_work = false;
        bool direct = true, panel_contact = false;
        std::string source = "joint";
        std::optional<geometry_msgs::msg::PoseStamped> panel_tool;
        bool tool_position_only = false;
        double tool_position_tolerance = 0., tool_orientation_tolerance = 0.;
        std::optional<right_arm::Plan> stored;
        std::optional<Joints> measured_at_plan_start;
        std::optional<MoveArm::Goal> planned_panel_request;
        bool refreshed_start = false;
        Clock::time_point preview_start{};
        std::optional<Joints> instant;
        std::shared_ptr<PanelGoal> panel_goal;
        rclcpp_action::Server<MoveArm>::SharedPtr panel_server;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub, mode_pub, plan_pub, collision_pub;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr source_pub, panel_status;
        rclcpp::Subscription<DirectTarget>::SharedPtr direct_sub;
        rclcpp::Subscription<CartesianTarget>::SharedPtr tool_sub;
        rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr takeover_sub;
        rclcpp::Service<SetBool>::SharedPtr mode_service, collision_service;
        rclcpp::Service<SelectSource>::SharedPtr source_service;
        vr::MotionState motion;
        Eigen::Isometry3d base = Eigen::Isometry3d::Identity();
        Eigen::Isometry3d filtered_hand = Eigen::Isometry3d::Identity();
        Clock::time_point filtered_at{}, planning_deadline{};
        std::optional<Eigen::Isometry3d> menu_target;
        std::optional<Joints> target;
        Joints initial = Joints::Zero(), previous_increment = Joints::Zero();
        std::unique_ptr<geo::Chain> chain;
        std::shared_ptr<right_arm::Scene> worker_scene;
        std::shared_ptr<std::atomic_bool> cancel;
        std::future<WorkResult> worker;
        std::optional<Execution> execution;
    };

    const std::filesystem::path share_ = ament_index_cpp::get_package_share_directory("arm_v2_cat_vr");
    Settings runtime_{share_ / "config/runtime.yaml"}, controls_{share_ / "config/right_arm.yaml"};
    Settings kinematics_{share_ / "config/kinematics.yaml"};
    tf2_ros::Buffer tf_{get_clock()};
    tf2_ros::TransformListener tf_listener_{tf_, this, false};
    std::optional<Eigen::Isometry3d> energy_pose_;
    const std::filesystem::path energy_mesh_ = ament_index_cpp::get_package_share_directory("arm_v2_cat_description") +
        "/meshes/energy_unit/energy_unit_centered.obj";
    const YAML::Node panel_runtime_ = YAML::LoadFile((share_ / "config/runtime.yaml").string());
    rclcpp::Service<SetEnergy>::SharedPtr energy_service_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr paths_;
    std::array<bool, kArmCount> path_visible_{};
    struct Visual { std::string link, mesh; urdf::Vector3 scale; Eigen::Isometry3d origin; };
    std::vector<Visual> visuals_;
    bool ghost_visible_ = false;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr ghost_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
    rclcpp::TimerBase::SharedPtr ghost_timer_;
    const YAML::Node planner_policy_ = YAML::LoadFile((share_ / "model/policy.yaml").string());
    YAML::Node obstacles_{YAML::NodeType::Sequence};
    right_arm::Scene scene_{share_ / "model"};
    std::array<Arm, kArmCount> arms_;
    std::vector<std::string> names_;
    std::vector<double> actual_, velocity_;
    std::array<double, kJointCount> feedback_buffer_{};
    bool feedback_valid_ = false, controllers_ready_ = false, listing_ = false;
    bool impedance_ = false, tool_only_ = false;
    std::optional<double> grip_goal_;
    std::optional<Joints> sim_hold_;
    std::optional<Eigen::Isometry3d> cargo_offset_;
    double support_z_ = 0., fall_speed_ = 0.;
    bool falling_ = false;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectoryPoint>::SharedPtr simulation_out_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr energy_out_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr support_out_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr grip_input_;
    bool external_ = false, external_still_ = false, reference_sent_ = false;
    double speed_scale_ = 1.0;
    Clock::time_point reference_origin_{}, reference_sent_at_{};
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectoryPoint>::SharedPtr trajectory_output_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr external_status_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr held_feedback_;
    std::optional<Joints> held_position_;
    Clock::time_point held_at_{};
    int home_owner_ = -1;
    Clock::time_point feedback_time_{}, controller_time_{}, last_tick_{}, list_time_{};
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr output_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr preview_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr feedback_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr obstacles_sub_;
    rclcpp::Client<ListControllers>::SharedPtr controller_client_;
    rclcpp::TimerBase::SharedPtr heartbeat_;
    int listener_ = -1, peer_ = -1;
    QByteArray incoming_, outgoing_;
    qsizetype outgoing_offset_ = 0;
    uint64_t input_sequence_ = 0, status_sequence_ = 0;
    QString session_id_;
    Clock::time_point outgoing_time_{};

    std::size_t joint_index(const std::string &name) const
    {
        const auto it = std::find(names_.begin(), names_.end(), name);
        if (it == names_.end()) { throw std::runtime_error("Missing controlled joint " + name); }
        return static_cast<std::size_t>(it - names_.begin());
    }

    Snapshot measured() const
    {
        Snapshot snapshot;
        for (std::size_t i = 0; i < names_.size(); ++i) {
            const double q = actual_[i];
            // Pitch1's J10010L reports adjacent codes around zero at ±25 / (2 * 65535) rad.
            const bool pitch1_zero = external_ && names_[i] == "right_link_003_joint" &&
                q >= -0.000192 && q < 0.0;
            snapshot.emplace(names_[i], pitch1_zero ? 0.0 : q);
        }
        return snapshot;
    }

    Joints measured_arm(const Arm &a) const
    {
        Joints result;
        for (std::size_t i = 0; i < a.indices.size(); ++i) { result[i] = actual_[a.indices[i]]; }
        return result;
    }

    /** Use only a recent stationary hold published by the external joint controller. */
    bool fresh_hold() const
    {
        return held_position_ && Clock::now() - held_at_ <
            std::chrono::duration<double>(runtime_.get<double>("motion.endpoint_state_timeout_s"));
    }

    /** Plan commands from the held target. Store the actual pose for admission after planning. */
    Snapshot planning_start(Arm &a)
    {
        auto state = measured();
        a.measured_at_plan_start.reset();
        if (external_) {
            if (!external_still_ || !fresh_hold()) { throw std::runtime_error("等待 外部控制器 确认保持目标并停稳。"); }
            a.measured_at_plan_start = measured_arm(a);
            for (std::size_t i = 0; i < a.indices.size(); ++i) { state.at(a.chain->names()[i]) = (*held_position_)[i]; }
        }
        return state;
    }

    void open_listener()
    {
        const int port = controls_.get<int>("tcp_port");
        if (port < 1 || port > 65535 || controls_.get<std::string>("tcp_host") != "127.0.0.1") {
            throw std::runtime_error("Invalid local VR listener");
        }
        listener_ = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (listener_ < 0) { throw std::runtime_error("Cannot create VR TCP listener"); }
        const int reuse = 1;
        ::setsockopt(listener_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_port = htons(static_cast<uint16_t>(port));
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (::bind(listener_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) || ::listen(listener_, 1)) {
            ::close(listener_); listener_ = -1;
            throw std::runtime_error("Cannot bind VR TCP port " + std::to_string(port));
        }
        RCLCPP_INFO(get_logger(), "VR input ready on 127.0.0.1:%d", port);
    }

    bool ready() const
    {
        const auto time = Clock::now();
        if (impedance_) {
            return feedback_valid_ && time - feedback_time_ <
                std::chrono::milliseconds(runtime_.get<int>("common.feedback_timeout_ms"));
        }
        return feedback_valid_ && controllers_ready_ &&
            time - feedback_time_ < std::chrono::milliseconds(runtime_.get<int>("common.feedback_timeout_ms")) &&
            time - controller_time_ < std::chrono::milliseconds(runtime_.get<int>("direct.controller_timeout_ms"));
    }

    bool fresh(const Arm &a) const
    {
        return peer_ >= 0 && a.hand.connected && a.hand.pose_valid && a.hand.input_valid &&
            Clock::now() - a.hand.sampled < std::chrono::milliseconds(controls_.get<int>("input_timeout_ms"));
    }

    void clear_work(Arm &a)
    {
        if (a.cancel) { a.cancel->store(true); }
        a.target.reset();
        a.panel_tool.reset();
        a.panel_contact = false;
        a.previous_increment.setZero();
        a.solver_collision = false;
    }

    /** Revoke the timed stream. The external controller owns its independent watchdog. */
    void close_reference()
    {
        if (!reference_sent_) { return; }
        trajectory_output_->publish(trajectory_msgs::msg::JointTrajectoryPoint{});
        reference_sent_ = false;
    }

    /** Stop pursuit and discard any asynchronous result from the prior gesture. */
    void detach(int index, const std::string &reason, bool collision)
    {
        close_reference();
        auto &a = arms_[index];
        if (impedance_ && feedback_valid_) { sim_hold_ = measured_arm(a); }
        clear_work(a);
        if (a.panel_goal) {
            MoveArm::Result result;
            result.message = reason.empty() ? "操作已停止。" : reason;
            finish_panel(a, result);
        }
        a.instant.reset();
        a.stored.reset();
        a.execution.reset();
        a.follow = a.homing = a.home_requested = a.menu_motion = a.planning_started = false;
        a.menu_target.reset();
        a.grip_armed = false;
        a.collision_latched = collision;
        a.error = reason;
        a.source = tool_only_ ? "tool" : (a.direct ? "joint" : "plan");
        if (home_owner_ == index) { home_owner_ = -1; }
        if (feedback_valid_) {
            a.frozen_fingers = std::array<double, 2>{actual_[a.fingers[0]], actual_[a.fingers[1]]};
            for (std::size_t j = 0; j < 7; ++j) { a.motion.position[j] = actual_[a.indices[j]]; }
        }
        a.motion.velocity.fill(0.);
        a.motion.acceleration.fill(0.);
    }

    void begin_plan(int index, bool menu)
    {
        auto &a = arms_[index];
        if (!fresh(a) || a.homing || a.execution || home_owner_ >= 0 || (menu && !a.reference)) { return; }
        if (a.panel_goal || a.instant) { return; }
        clear_work(a);
        a.stored.reset();
        a.home_requested = false;
        a.refreshed_start = false;
        a.homing = true;
        a.menu_motion = menu;
        a.follow = a.planning_started = a.grip_armed = a.collision_latched = false;
        a.error.clear();
        a.planning_deadline = Clock::now() + std::chrono::milliseconds(runtime_.get<int>("motion.mode_timeout_ms"));
        if (menu) {
            a.menu_target = vr::relative_target(a.hand.pose, a.reference->hand, a.reference->tool, a.reference->axes);
        } else {
            a.reference.reset();
            home_owner_ = index;
        }
    }

    /** Take one measured snapshot when the finger setpoint and arm are settled. */
    void request_plan(Arm &a)
    {
        YAML::Node request;
        request["arm"] = a.side;
        request["mode"] = a.menu_motion ? "pose" : "initial";
        try { request["joints"] = planning_start(a); }
        catch (const std::runtime_error &error) {
            detach(0, error.what(), false);
            return;
        }
        request["obstacles"] = YAML::Clone(obstacles_);
        if (a.menu_target) {
            const auto &goal = *a.menu_target;
            const Eigen::Quaterniond q(goal.linear());
            request["target"]["xyz"] = std::vector<double>{goal.translation().x(), goal.translation().y(), goal.translation().z()};
            request["target"]["xyzw"] = std::vector<double>{q.x(), q.y(), q.z(), q.w()};
        }
        a.cancel = std::make_shared<std::atomic_bool>(false);
        a.planning_started = a.planning_work = true;
        a.panel_work = false;
        a.worker = std::async(std::launch::async, [scene=a.worker_scene, policy=YAML::Clone(planner_policy_),
                                                  request=std::move(request), cancel=a.cancel,
                                                  energy=energy_pose_, cargo=cargo_offset_, simulate=impedance_, mesh=energy_mesh_,
                                                  scale=runtime_.get<double>("energy.mesh_scale")]() {
            WorkResult result;
            try {
                if (energy) { scene->set_energy(mesh, *energy, scale, cargo, simulate); } else { scene->clear_energy(); }
                result.plan = right_arm::plan(*scene, policy, request, {}, [&]() {
                    if (cancel->load()) { throw std::runtime_error("Planning cancelled"); }
                });
            } catch (const std::exception &e) { result.error = e.what(); }
            return result;
        });
    }

    /** Retain the verified positions, velocities and timestamps through execution. */
    void start_execution(int index, const right_arm::Plan &plan)
    {
        auto &a = arms_[index];
        // This is a plan-admission check, independent of the execution endpoint tolerance.
        const double start_tolerance = runtime_.get<double>(external_
            ? "motion.external_plan_start_tolerance_rad" : "motion.plan_start_tolerance_rad");
        const Joints &first = plan.samples.front().position;
        const Joints actual = measured_arm(a);
        const bool drift = (actual - a.measured_at_plan_start.value_or(first)).cwiseAbs().maxCoeff() > start_tolerance;
        if (external_) {
            if (!ready() || !external_still_ || !fresh_hold() || !a.measured_at_plan_start || reference_sent_) {
                detach(index, "执行前未取得新鲜的停稳保持反馈。", false);
                return;
            }
            const bool changed_hold = (*held_position_ - first).cwiseAbs().maxCoeff() > 0.00001;
            if ((drift || changed_hold) && !a.refreshed_start) {
                // Rebuild just this goal. Keep the original action handle and cancellation owner.
                a.refreshed_start = true;
                a.stored.reset();
                RCLCPP_WARN(get_logger(), "执行起点变化，从最新保持目标和实测夹爪重新规划本段。");
                if (a.panel_goal && a.planned_panel_request) {
                    launch_panel_plan(a, *a.planned_panel_request, planning_start(a));
                } else if (a.homing) {
                    request_plan(a);
                } else {
                    detach(index, "缺少可恢复的规划目标。", false);
                }
                return;
            }
            if (changed_hold) {
                detach(index, "重新规划期间保持目标再次变化，本段未发送。", false);
                return;
            }
            // The device owns the command start. FCL checks the measured-to-held gap
            // with the current finger geometry before a single timed point is admitted.
            auto begin = actual_;
            for (std::size_t i=0; i<a.indices.size(); ++i) { begin[a.indices[i]]=first[i]; }
            std::string failure;
            if (!safe_segment(begin, {}, &failure)) {
                detach(index, "实测位置至轨迹起点碰撞：" + failure, true);
                return;
            }
            if (drift) { RCLCPP_WARN(get_logger(), "实测起点偏差 %.4f rad，连接段已复核。",
                                      (actual - *a.measured_at_plan_start).cwiseAbs().maxCoeff()); }
        } else if (drift) {
            detach(index, "关节已离开规划起点，请重新规划。", false);
            return;
        }
        RCLCPP_INFO(get_logger(), "STANDALONE_PLAN arm=%s mode=%s goals=%zu checks=%zu search_ms=%.2f",
                    a.side.c_str(), a.menu_motion ? "pose" : "initial", plan.goals, plan.collision_checks, plan.search_ms);
        if (plan.samples.size() == 1) { complete_execution(index); return; }
        auto message = std::make_shared<trajectory_msgs::msg::JointTrajectory>();
        message->joint_names.assign(a.chain->names().begin(), a.chain->names().end());
        for (const auto &sample : plan.samples) {
            trajectory_msgs::msg::JointTrajectoryPoint point;
            point.positions.assign(sample.position.data(), sample.position.data() + 7);
            point.velocities.assign(sample.velocity.data(), sample.velocity.data() + 7);
            point.accelerations.assign(sample.acceleration.data(), sample.acceleration.data() + 7);
            point.time_from_start = rclcpp::Duration::from_seconds(sample.time);
            message->points.push_back(std::move(point));
        }
        Execution execution;
        execution.origin = now();
        message->header.stamp = execution.origin;
        execution.trajectory = std::make_unique<joint_trajectory_controller::Trajectory>(
            execution.origin, message->points.front(), message);
        execution.duration = plan.samples.back().time;
        execution.contact_from = plan.contact_from_s;
        execution.endpoint = plan.samples.back().position;
        a.execution = std::move(execution);
        if (external_) { reference_origin_ = {}; }
    }

    void complete_execution(int index)
    {
        auto &a = arms_[index];
        if (a.panel_goal) {
            MoveArm::Result result;
            result.success = true;
            result.message = impedance_ ? "参考轨迹已送完，继续柔顺跟随末端目标。" : "已完成执行。";
            if (a.instant) {
                result.joint_names.assign(a.chain->names().begin(), a.chain->names().end());
                result.joint_targets_rad.assign(a.instant->data(), a.instant->data() + 7);
            }
            finish_panel(a, result);
            const bool direct = a.direct;
            const auto final_reference = sim_hold_;
            detach(index, {}, false);
            if (impedance_) { sim_hold_ = final_reference; }
            a.direct = direct;
            return;
        }
        const bool menu = a.menu_motion;
        if (!menu) {
            const auto axes = fresh(a) ? vr::heading_axes(a.hand.pose.linear()) : std::nullopt;
            if (!axes) { detach(index, "校准未完成：请保持定位，手柄水平朝前后重新长按。", false); return; }
            a.reference = Reference{a.hand.pose, a.chain->forward(measured_arm(a)), *axes};
        }
        detach(index, {}, false);
        RCLCPP_INFO(get_logger(), "STANDALONE_EXECUTED arm=%s mode=%s", a.side.c_str(), menu ? "pose" : "initial");
    }

    /** Support extent of the 95 mm diameter, 150 mm tall cylindrical unit. */
    static double vertical_radius(const Eigen::Isometry3d &pose)
    {
        const double z = std::clamp(std::abs(pose.linear()(2, 2)), 0., 1.);
        return .075 * z + .0475 * std::sqrt(1. - z * z);
    }

    /** Attach only at measured two-jaw contact. Keep the measured TCP-to-COM offset
     * through transport; opening the fingers releases onto the scene support plane. */
    void update_sim_cargo(const right_arm::Snapshot &state, const Arm &arm, double goal, double dt, unsigned touching)
    {
        if (!energy_pose_) { return; }
        const auto tcp = scene_.link_poses(state).at("right_tool0");
        const double angle = (actual_[arm.fingers[0]] + actual_[arm.fingers[1]]) * .5;
        if (cargo_offset_) {
            *energy_pose_ = tcp * *cargo_offset_;
            if (goal > angle + 0.0001) {
                cargo_offset_.reset(); falling_ = true; fall_speed_ = 0.;
                scene_.set_energy(energy_mesh_, *energy_pose_, runtime_.get<double>("energy.mesh_scale"), std::nullopt, impedance_);
                invalidate_panel_paths();
            }
        } else if (goal < angle - 0.0001 && touching == 3u) {
            cargo_offset_ = tcp.inverse() * *energy_pose_;
            scene_.set_energy(energy_mesh_, *energy_pose_, runtime_.get<double>("energy.mesh_scale"), cargo_offset_, impedance_);
            falling_ = false; invalidate_panel_paths();
        }
        if (falling_) {
            fall_speed_ += 9.80665 * dt;
            const double rest = support_z_ + vertical_radius(*energy_pose_);
            auto &z = energy_pose_->translation().z();
            z = std::max(rest, z - fall_speed_ * dt);
            falling_ = z > rest;
            scene_.set_energy(energy_mesh_, *energy_pose_, runtime_.get<double>("energy.mesh_scale"), std::nullopt, impedance_);
        }
        geometry_msgs::msg::PoseArray msg;
        msg.header.frame_id = "right_base_link"; msg.header.stamp = now();
        msg.poses.push_back(panel::pose_message(arm.base.inverse() * *energy_pose_));
        if (cargo_offset_) { msg.poses.push_back(panel::pose_message(*cargo_offset_)); }
        energy_out_->publish(msg);
    }

    #include "panel_control.inc"

    void poll_worker(int index)
    {
        auto &a = arms_[index];
        if (!a.worker.valid() || a.worker.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) { return; }
        auto result = a.worker.get();
        if (a.panel_work) {
            if (!a.panel_goal || a.cancel->load()) { return; }
            if (result.panel_outcome) {
                if (result.panel_outcome->path) {
                    if ((a.panel_goal->get_goal()->execute_after_planning || a.panel_goal->get_goal()->goal_type == MoveArm::Goal::GOAL_EXECUTE_PLAN)) {
                        const auto &path = *result.panel_outcome->path;
                        a.stored = std::move(*result.panel_outcome->path);
                        a.preview_start = Clock::now();
                        if (!external_) {
                            start_execution(index, *a.stored);
                            publish_paths();
                        }
                        return;
                    }
                    a.stored = std::move(*result.panel_outcome->path);
                    a.preview_start = Clock::now();
                    publish_panel_state(a);
                    publish_paths();
                }
                finish_panel(a, result.panel_outcome->result);
            } else {
                MoveArm::Result failure;
                failure.message = result.error;
                finish_panel(a, failure);
            }
            return;
        }
        if (a.cancel->load() || ((!a.panel_tool || a.follow) && !fresh(a))) { return; }
        if (a.planning_work) {
            if (!a.homing) { return; }
            if (result.plan) { start_execution(index, *result.plan); }
            else { detach(index, result.error, false); }
        } else if (a.follow || a.panel_tool) {
            a.target = result.target;
            a.previous_increment = result.increment;
            a.solver_collision = result.collision;
            a.error = result.error;
        }
    }

    /** Use the same local geometric continuation as the original Grip path. */
    void request_follow(Arm &a)
    {
        const double elapsed = std::chrono::duration<double>(a.hand.sampled - a.filtered_at).count();
        if (elapsed > 0.0) {
            const double alpha = -std::expm1(-elapsed / 0.020);
            a.filtered_hand.translation() += alpha * (a.hand.pose.translation() - a.filtered_hand.translation());
            a.filtered_hand.linear() = Eigen::Quaterniond(a.filtered_hand.linear())
                .slerp(alpha, Eigen::Quaterniond(a.hand.pose.linear())).normalized().toRotationMatrix();
            a.filtered_at = a.hand.sampled;
        }
        const auto goal = a.follow ? vr::relative_target(a.filtered_hand, a.reference->hand, a.reference->tool, a.reference->axes) :
            panel::transform(a.panel_tool->pose, a.tool_position_only);
        const auto measured_q = measured_arm(a);
        const auto measured_tcp = a.chain->forward(measured_q);
        auto seed = measured_q;
        if (tool_only_ && impedance_ && sim_hold_) {
            // Continue a checked, rate-limited reference across measurement noise.
            // A pushed arm or a divergent joint branch starts again at measured state.
            const auto previous = a.chain->forward(*sim_hold_);
            if (((*sim_hold_) - measured_q).cwiseAbs().maxCoeff() <= controls_.get<double>("motion.trajectory_lead_rad") &&
                (previous.translation() - measured_tcp.translation()).norm() <= runtime_.get<double>("follow.translation_step_m") &&
                Eigen::Quaterniond(previous.linear()).angularDistance(Eigen::Quaterniond(measured_tcp.linear())) <= runtime_.get<double>("follow.rotation_step_rad")) {
                seed = *sim_hold_;
            }
        }
        const auto current = a.chain->forward(seed);
        const double distance = (goal.translation() - current.translation()).norm();
        const Eigen::Quaterniond from(current.linear()), to(goal.linear());
        const double angle = !a.follow && a.tool_position_only ? 0. : from.angularDistance(to);
        if (distance < 1e-7 && angle < 1e-7) {
            if (!(tool_only_ && impedance_)) { a.target.reset(); }
            else { a.target = seed; }
            return;
        }
        // Ruckig approaches each IK endpoint at zero speed. Look ahead along the
        // requested TCP line so that a 20 mm waypoint does not become a repeated
        // stop. Every emitted sample still starts its collision check at the real arm.
        const double lookahead = tool_only_ && impedance_ ? 3.0 : 1.0;
        const double fraction = std::min({1.0, lookahead*runtime_.get<double>("follow.translation_step_m") / std::max(distance, 1e-12),
            lookahead*runtime_.get<double>("follow.rotation_step_rad") / std::max(angle, 1e-12)});
        const auto continuity = runtime_.get<double>("follow.continuity_rad");
        const auto refinements = runtime_.get<int>("follow.step_refinements");
        geo::Options options;
        options.position_only = !a.follow && a.tool_position_only;
        options.position_tolerance = kinematics_.get<double>("arm.position_threshold");
        options.orientation_tolerance = kinematics_.get<double>("arm.orientation_threshold");
        if (!a.follow && a.tool_position_tolerance > 0.) { options.position_tolerance = std::min(options.position_tolerance, a.tool_position_tolerance); }
        if (!a.follow && a.tool_orientation_tolerance > 0.) { options.orientation_tolerance = std::min(options.orientation_tolerance, a.tool_orientation_tolerance); }
        options.iterations = kinematics_.get<int>("arm.geometric_iterations");
        options.timeout_s = runtime_.get<double>("motion.pose_local_ik_timeout_s");
        if (tool_only_ && impedance_ && a.target) {
            // Keep an accepted endpoint while it satisfies the handle. Re-solving
            // a redundant seven-axis chain on every sample can walk the elbow at a fixed TCP.
            const auto endpoint=a.chain->forward(*a.target);
            const double remaining=(endpoint.translation()-goal.translation()).norm();
            const double turn=Eigen::Quaterniond(endpoint.linear()).angularDistance(to);
            if (remaining<=0.5*options.position_tolerance &&
                (options.position_only || turn<=0.5*options.orientation_tolerance)) { return; }
        }
        a.cancel = std::make_shared<std::atomic_bool>(false);
        a.planning_work = a.panel_work = false;
        a.worker = std::async(std::launch::async,
            [scene=a.worker_scene, names=a.chain->names(), side=a.side, initial=a.initial, previous=a.previous_increment,
             state=measured(), obstacles=YAML::Clone(obstacles_), cancel=a.cancel, seed, current, goal, from, to,
             distance, angle, fraction, continuity, refinements, options, energy=energy_pose_, cargo=cargo_offset_, simulate=impedance_,
             mesh=energy_mesh_, scale=runtime_.get<double>("energy.mesh_scale")]() mutable {
                WorkResult result;
                try {
                    scene->set_obstacles(obstacles);
                    if (energy) { scene->set_energy(mesh, *energy, scale, cargo, simulate); } else { scene->clear_energy(); }
                    geo::Chain chain(scene->robot(), side + "_tool0", side + "_base_link");
                    const auto deadline = Clock::now() + std::chrono::duration<double>(options.timeout_s);
                    // Keep local continuity rejection separate from scene validity.
                    bool discontinuous = false;
                    std::string scene_reason;
                    options.accept = [&](const Joints &q) {
                        if (cancel->load()) return false;
                        if ((q - seed).cwiseAbs().maxCoeff() > continuity) { discontinuous = true; return false; }
                        for (int i = 0; i < 7; ++i) { state.at(names[i]) = q[i]; }
                        if (!scene->valid(state, &scene_reason)) {
                            if (scene_reason.rfind("Joint bounds:", 0) != 0) {
                                result.collision = true;
                                result.error = scene_reason;
                            }
                            return false;
                        }
                        return true;
                    };
                    for (int i = 0; i <= refinements && !cancel->load(); ++i) {
                        auto local = options;
                        local.timeout_s = std::chrono::duration<double>(deadline - Clock::now()).count();
                        if (local.timeout_s <= 0.0) { break; }
                        const double step = std::ldexp(fraction, -i);
                        auto waypoint = current;
                        waypoint.translation() += step * (goal.translation() - current.translation());
                        if (!local.position_only) { waypoint.linear() = from.slerp(step, to).toRotationMatrix(); }
                        if (distance > 0.0) { local.position_tolerance = std::min(local.position_tolerance, std::max(1e-9, distance * step * 0.2)); }
                        if (angle > 0.0) { local.orientation_tolerance = std::min(local.orientation_tolerance, std::max(1e-8, angle * step * 0.2)); }
                        const auto solved = chain.coordinate(waypoint, seed, initial, previous, local);
                        if (solved.status == geo::Status::success) {
                            result.target = solved.joints;
                            result.increment = solved.joints - seed;
                            result.collision = false;
                            result.error.clear();
                            break;
                        }
                    }
                    if (!result.target && !result.collision) {
                        if (!scene_reason.empty()) result.error = scene_reason;
                        else if (discontinuous) result.error = "跟随暂停：逆解超过单步关节连续性限制。";
                        else result.error = "跟随暂停：局部逆解在预算内未收敛。";
                    }
                } catch (const std::exception &e) { result.error = e.what(); }
                return result;
            });
    }

    /** Admit an entire fresh hand snapshot atomically, with strict numeric and
     * quaternion checks. Invalid tracking never becomes an artificial zero pose.
     */
    Hand parse_hand(const QJsonValue &value, Clock::time_point sampled) const
    {
        Hand hand;
        hand.sampled = sampled;
        if (!value.isObject()) { return hand; }
        const auto object = value.toObject();
        hand.connected = object.value("connected").toBool();
        hand.pose_valid = hand.connected && object.value("pose_valid").toBool();
        hand.input_valid = hand.connected && object.value("input_valid").toBool();
        hand.system_available = hand.connected && object.value("system_available").toBool();
        hand.system_pressed = object.value("system_pressed").toBool();
        hand.grip_pressed = object.value("grip_pressed").toBool();
        hand.menu_pressed = object.value("menu_pressed").toBool();
        const auto position = object.value("position").toArray();
        const auto rotation = object.value("quaternion").toArray();
        hand.pose_valid = hand.pose_valid && position.size() == 3 && rotation.size() == 4;
        for (const auto item : position) { hand.pose_valid = hand.pose_valid && item.isDouble() && std::isfinite(item.toDouble()); }
        for (const auto item : rotation) { hand.pose_valid = hand.pose_valid && item.isDouble() && std::isfinite(item.toDouble()); }
        if (hand.pose_valid) {
            Eigen::Quaterniond q(rotation[0].toDouble(), rotation[1].toDouble(), rotation[2].toDouble(), rotation[3].toDouble());
            hand.pose_valid = std::abs(q.norm() - 1.0) <= runtime_.get<double>("common.quaternion_norm_tolerance");
            if (hand.pose_valid) {
                hand.pose.translation() = Eigen::Vector3d(position[0].toDouble(), position[1].toDouble(), position[2].toDouble());
                hand.pose.linear() = q.normalized().toRotationMatrix();
            }
        }
        const auto trigger = object.value("trigger");
        hand.input_valid = hand.input_valid && trigger.isDouble() && std::isfinite(trigger.toDouble()) &&
            trigger.toDouble() >= 0.0 && trigger.toDouble() <= 1.0;
        if (hand.input_valid) { hand.trigger = trigger.toDouble(); }
        return hand;
    }

    /** Decode bounded exact integers before conversion; oversized JSON numbers
     * must never overflow a C++ integer or wrap a watchdog timestamp.
     */
    static std::optional<int64_t> wire_integer(const QJsonValue &value)
    {
        if (value.isString()) {
            bool ok = false;
            const auto result = value.toString().toLongLong(&ok);
            if (ok && result > 0 && result <= 9007199254740991LL) { return result; }
        } else if (value.isDouble()) {
            const double number = value.toDouble();
            if (std::isfinite(number) && number > 0.0 && number <= 9007199254740991.0 && std::floor(number) == number) {
                return static_cast<int64_t>(number);
            }
        }
        return std::nullopt;
    }

    /** Show the real current VR preview, including detached clutch motion; a menu plan displays its locked goal. */
    void publish_preview()
    {
        if (!feedback_valid_) { return; }
        visualization_msgs::msg::MarkerArray markers;
        for (int index = 0; index < kArmCount; ++index) {
            const auto &a=arms_[index];
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id="world"; marker.header.stamp=now(); marker.ns="vr_target";marker.id=index;
            marker.type=visualization_msgs::msg::Marker::ARROW;
            marker.action=a.reference && fresh(a)?visualization_msgs::msg::Marker::ADD:visualization_msgs::msg::Marker::DELETE;
            if (marker.action==visualization_msgs::msg::Marker::ADD) {
                const auto local=a.menu_motion && a.menu_target?*a.menu_target:
                    vr::relative_target(a.follow ? a.filtered_hand : a.hand.pose,
                        a.reference->hand,a.reference->tool,a.reference->axes);
                const Eigen::Isometry3d goal=a.base * local;
                marker.pose.position.x=goal.translation().x(); marker.pose.position.y=goal.translation().y(); marker.pose.position.z=goal.translation().z();
                const Eigen::Quaterniond q(goal.linear()*Eigen::AngleAxisd(-1.5707963267948966,Eigen::Vector3d::UnitY()));
                marker.pose.orientation.x=q.x();marker.pose.orientation.y=q.y();marker.pose.orientation.z=q.z();marker.pose.orientation.w=q.w();
                marker.scale.x=.08; marker.scale.y=.012; marker.scale.z=.018;
                marker.color.a = .9; marker.color.r = .95; marker.color.g = .6; marker.color.b = .15;
            }
            markers.markers.push_back(marker);
        }
        preview_->publish(markers);
    }

    /** TCP frames are self-contained and ordered. A stale/duplicate frame cannot
     * refresh the watchdog, run a gesture, or enqueue a movement after reconnect.
     */
    void receive_frame(const QJsonObject &object)
    {
        // Echo a monotonic clock probe before admitting Windows-timestamped input.
        // Offset estimation stays on the sender; ROS validates translated sample
        // ages exactly as before, without relaxing stale-input watchdog limits.
        if (object.value("type").toString() == "clock") {
            const auto client_ms = wire_integer(object.value("client_ms"));
            if (client_ms && peer_ >= 0) {
                const QJsonObject reply{{"type", "clock"}, {"client_ms", QString::number(*client_ms)},
                    {"monotonic_ms", QString::number(std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch()).count())}};
                outgoing_ += QJsonDocument(reply).toJson(QJsonDocument::Compact) + '\n';
                outgoing_time_ = Clock::now();
            }
            return;
        }
        if (object.value("type").toString() == "pause") {
            for (int i = 0; i < kArmCount; ++i) {
                arms_[i].hand = Hand{}; arms_[i].gesture = vr::SystemGesture{};
                detach(i, "控制输入已暂停。", false);
            }
            return;
        }
        if (object.value("type").toString() != "frame" || object.value("schema").toInt() != 2) { return; }
        const auto sequence = wire_integer(object.value("sequence"));
        const auto sampled_ms = wire_integer(object.value("sample_mono_ms"));
        if (!sequence || !sampled_ms || static_cast<uint64_t>(*sequence) <= input_sequence_) { return; }
        // Wall-clock corrections must never expire an otherwise fresh hand frame.
        const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch()).count() - *sampled_ms;
        if (age < -30 || age > controls_.get<int>("input_timeout_ms")) { return; }
        const auto sampled = Clock::now() - std::chrono::milliseconds(std::max<qint64>(0, age));
        const auto hand = parse_hand(object.value("right"), sampled);
        const auto session = object.value("session").toString();
        if (session.isEmpty() || session.size() > 64) { return; }
        if (session != session_id_) {
            // A fresh engine run invalidates the VR reference even when this
            // ROS scene is reused. Reconnect/pause retain the same token.
            for (int index = 0; index < kArmCount; ++index) {
                detach(index, {}, false);
                arms_[index].reference.reset();
                // A key already held across a new run must be released first;
                // elapsed press time and pending clicks belong to the old run.
                arms_[index].hand = Hand{}; arms_[index].gesture = vr::SystemGesture{};
            }
            session_id_ = session;
        }
        input_sequence_ = static_cast<uint64_t>(*sequence);
        for (int index = 0; index < kArmCount; ++index) {
            auto &a = arms_[index];
            const bool was_fresh = fresh(a);
            a.hand = hand;
            if (!fresh(a)) {
                a.gesture = vr::SystemGesture{};
                if (a.follow) { detach(index, "手柄输入失效，已脱离。", false); }
                continue;
            }
            if (!was_fresh) { a.gesture = vr::SystemGesture{}; a.target.reset(); a.solver_collision = false; }
            // Busy arms consume key states without queuing future commands. Reacquisition needs release.
            if (a.homing || a.execution || a.panel_goal || a.instant) {
                a.grip_armed = a.menu_armed = false;
                a.grip_down = a.hand.grip_pressed; a.menu_down = a.hand.menu_pressed;
                continue;
            }
            if (!was_fresh) { a.grip_armed = a.menu_armed = false; }
            if (!a.hand.grip_pressed) { a.grip_armed = true; }
            if (!a.hand.menu_pressed) { a.menu_armed = true; }
            if (a.hand.grip_pressed && !a.grip_down && a.grip_armed && a.reference) {
                // Clutch capture preserves calibrated world axes and starts from this arm's measured TCP.
                a.reference->hand = a.hand.pose;
                a.reference->tool = a.chain->forward(measured_arm(a));
                a.filtered_hand = a.hand.pose;
                a.filtered_at = sampled;
                a.follow = true;
                a.direct = true;
                a.stored.reset();
                a.source = "tool";
                a.error.clear(); a.collision_latched = false;
                clear_work(a);
            }
            if (!a.hand.grip_pressed && a.grip_down && a.follow) { detach(index, "", false); }
            if (a.hand.menu_pressed && !a.menu_down && a.menu_armed && a.reference) { begin_plan(index, true); }
            a.grip_down = a.hand.grip_pressed; a.menu_down = a.hand.menu_pressed;
            if (a.hand.system_available && !a.menu_motion) {
                const auto event = a.gesture.update(a.hand.system_pressed, sampled,
                    std::chrono::milliseconds(controls_.get<int>("double_click_ms")),
                    std::chrono::milliseconds(controls_.get<int>("long_press_ms")));
                if (event == vr::SystemGesture::Event::home) { a.home_requested = true; }
            }

        }
        publish_preview();
    }

    /** Read/write without blocking the servo. Partial JSON and partial writes
     * retain framing; a stalled peer is disconnected instead of accumulating data.
     */
    void poll_transport()
    {
        while (true) {
            const int accepted = ::accept4(listener_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
            if (accepted < 0) { break; }
            if (peer_ >= 0) { ::close(accepted); continue; }
            peer_ = accepted;
            int nodelay = 1;
            ::setsockopt(peer_, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
            incoming_.clear(); outgoing_.clear(); outgoing_offset_ = 0; input_sequence_ = 0;
            for (auto &a : arms_) { a.hand = Hand{}; a.gesture = vr::SystemGesture{}; }
        }
        if (peer_ < 0) { return; }
        char buffer[8192];
        std::size_t received = 0;
        while (received < 65536) {
            const auto count = ::recv(peer_, buffer, sizeof(buffer), MSG_DONTWAIT);
            if (count == 0) { disconnect_peer(); return; }
            if (count < 0) {
                if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) { disconnect_peer(); }
                break;
            }
            incoming_.append(buffer, static_cast<int>(count));
            received += static_cast<std::size_t>(count);
            if (incoming_.size() > 65536) { disconnect_peer(); return; }
        }
        int frames = 0;
        qsizetype newline;
        while ((newline = incoming_.indexOf('\n')) >= 0 && frames++ < 64) {
            const auto line = incoming_.left(newline);
            incoming_.remove(0, newline + 1);
            QJsonParseError error;
            const auto document = QJsonDocument::fromJson(line, &error);
            if (error.error != QJsonParseError::NoError || !document.isObject()) { disconnect_peer(); return; }
            receive_frame(document.object());
        }
        if (!outgoing_.isEmpty()) {
            const auto count = ::send(peer_, outgoing_.constData() + outgoing_offset_,
                                      static_cast<std::size_t>(outgoing_.size() - outgoing_offset_), MSG_NOSIGNAL | MSG_DONTWAIT);
            if (count > 0) {
                outgoing_offset_ += count;
                if (outgoing_offset_ == outgoing_.size()) { outgoing_.clear(); outgoing_offset_ = 0; }
            } else if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) { disconnect_peer(); return; }
            if (!outgoing_.isEmpty() && Clock::now() - outgoing_time_ > std::chrono::milliseconds(controls_.get<int>("input_timeout_ms"))) {
                disconnect_peer();
            }
        }
    }

    void disconnect_peer()
    {
        if (peer_ >= 0) { ::close(peer_); peer_ = -1; }
        incoming_.clear(); outgoing_.clear(); outgoing_offset_ = 0; input_sequence_ = 0;
        for (int index = 0; index < kArmCount; ++index) {
            auto &a = arms_[index];
            a.hand = Hand{}; a.gesture = vr::SystemGesture{};
            if (a.homing || a.home_requested) { detach(index, "连接中断，旧规划任务已清除。", false); }
            if (a.follow) { detach(index, "连接中断，已脱离。", false); }
        }
    }

    /** Check the arm and both fingers in the current FCL world.
     * Bound the joint increment per check, including if Grip jumps to a new IK target.
     */
    bool safe_segment(const std::vector<double> &next, const std::array<double, kArmCount> &trajectory_time,
                      std::string *failure = nullptr)
    {
        const auto start = measured();
        double maximum = 0.0;
        for (std::size_t i = 0; i < names_.size(); ++i) {
            maximum = std::max(maximum, std::abs(next[i] - start.at(names_[i])));
        }
        const auto samples = std::max(1, static_cast<int>(std::ceil(maximum / runtime_.get<double>("motion.trajectory_check_step_rad"))));
        auto state = start;
        for (int sample = (external_ || (impedance_ && (tool_only_ || speed_scale_ < 1.0))) ? 0 : 1; sample <= samples; ++sample) {
            const double fraction = static_cast<double>(sample) / samples;
            for (std::size_t i = 0; i < names_.size(); ++i) {
                const double from = start.at(names_[i]);
                state.at(names_[i]) = sample == samples ? next[i] : from + fraction * (next[i] - from);
            }
            unsigned contact = 0;
            for (int index = 0; index < kArmCount; ++index) {
                const auto &a = arms_[index];
                if (a.execution) {
                    const auto &execution = *a.execution;
                    const double at = execution.elapsed + fraction * (trajectory_time[index] - execution.elapsed);
                    if (at > execution.contact_from) { contact |= 1u << index; }
                } else if (a.panel_contact) { contact |= 1u << index; }
            }
            if (!scene_.valid(state, failure, contact)) { return false; }
        }
        return true;
    }

    void tick(bool new_feedback)
    {
        if (!rclcpp::ok()) { return; }
        poll_transport();
        const auto time = Clock::now();
        if (!ready()) {
            for (int index = 0; index < kArmCount; ++index) {
                auto &a = arms_[index];
                if (a.homing || a.home_requested || a.follow || a.execution || a.panel_goal || a.target ||
                    (external_ && (a.panel_tool || reference_sent_))) {
                    detach(index, "后端未就绪，运动已停止。", false);
                }
                a.motion_initialized = false;
            }
            return;
        }
        for (int index = 0; index < kArmCount; ++index) {
            auto &a = arms_[index];
            if ((a.follow || a.homing || a.home_requested) && !fresh(a)) {
                detach(index, "手柄输入失效，已脱离。", false);
            }
            if (a.homing && ((!a.execution && time >= a.planning_deadline) ||
                (a.execution && time - a.execution->admitted > std::chrono::milliseconds(runtime_.get<int>("motion.execution_timeout_ms"))))) {
                detach(index, a.execution ? "执行超时。" : (a.planning_started ? "规划超时。" : "等待规划起点停稳超时。"), false);
            }
            if (external_ && a.panel_tool &&
                (now() - rclcpp::Time(a.panel_tool->header.stamp)).seconds() * 1000. >
                    runtime_.get<int>("follow.target_timeout_ms")) {
                detach(index, "末端目标已超时。", false);
            }
            if (a.panel_goal && a.panel_goal->is_canceling()) {
                detach(index, "操作已取消。", false);
            }
            if (a.execution && !a.homing && time - a.execution->admitted >
                    std::chrono::milliseconds(runtime_.get<int>("motion.execution_timeout_ms"))) {
                detach(index, "轨迹执行超时。", false);
            }
            poll_worker(index);
            if (external_ && a.panel_goal && a.stored && !a.execution &&
                (a.panel_goal->get_goal()->execute_after_planning || a.panel_goal->get_goal()->goal_type == MoveArm::Goal::GOAL_EXECUTE_PLAN)) {
                // A single unsettled feedback frame may arrive as planning finishes.
                // Admit from a fresh settled measurement and check the plan start then.
                if (new_feedback && external_still_ && fresh_hold()) {
                    start_execution(index, *a.stored);
                    publish_paths();
                } else if (time - a.preview_start >=
                           std::chrono::milliseconds(runtime_.get<int>("motion.ready_timeout_ms"))) {
                    detach(index, "规划完成后机械臂仍未停稳，未下发轨迹。", false);
                }
            }
        }
        if (!new_feedback) { return; }

        if (external_ && reference_sent_ && time - reference_sent_at_ < std::chrono::milliseconds(19)) { return; }
        const double dt = std::clamp(std::chrono::duration<double>(time - last_tick_).count(), 0.0, 0.02);
        last_tick_ = time;
        if (home_owner_ < 0) {
            for (int index = 0; index < kArmCount; ++index) {
                if (arms_[index].home_requested && fresh(arms_[index])) {
                    begin_plan(index, false);
                    break;
                }
            }
        }
        auto next = actual_;
        std::array<vr::MotionState, kArmCount> proposed;
        std::array<bool, kArmCount> sampled{};
        std::array<double, kArmCount> trajectory_time{};
        for (int index = 0; index < kArmCount; ++index) {
            auto &a = arms_[index];
            if (!a.motion_initialized) {
                const auto q = measured_arm(a);
                std::copy(q.data(), q.data() + 7, a.motion.position.begin());
                a.motion_initialized = true;
            }
            if (a.homing && !a.execution && !a.planning_started && !a.worker.valid() &&
                std::all_of(a.motion.velocity.begin(), a.motion.velocity.end(), [](double v) { return std::abs(v) < 1e-3; }) &&
                std::all_of(a.motion.acceleration.begin(), a.motion.acceleration.end(), [](double v) { return std::abs(v) < 1e-2; })) {
                request_plan(a);
            }
            if ((a.follow || a.panel_tool) && !a.worker.valid()) { request_follow(a); }
            if (a.execution) {
                auto &execution = *a.execution;
                if (external_ && !reference_sent_) { reference_origin_ = time; }
                const double elapsed = external_
                    ? std::chrono::duration<double>(time - reference_origin_).count()
                    : execution.elapsed + dt;
                trajectory_time[index] = std::min(execution.duration, elapsed);
                trajectory_msgs::msg::JointTrajectoryPoint sample;
                joint_trajectory_controller::TrajectoryPointConstIter begin, end;
                if (!execution.trajectory->sample(execution.origin + rclcpp::Duration::from_seconds(trajectory_time[index]),
                    joint_trajectory_controller::interpolation_methods::InterpolationMethod::VARIABLE_DEGREE_SPLINE,
                    sample, begin, end, false) || sample.positions.size() != 7) {
                    detach(index, "无法读取执行轨迹。", false);
                    continue;
                }
                for (std::size_t j = 0; j < 7; ++j) {
                    proposed[index].position[j] = sample.positions[j];
                    proposed[index].velocity[j] = sample.velocities.size() == 7 ? sample.velocities[j] : 0.;
                    proposed[index].acceleration[j] = sample.accelerations.size() == 7 ? sample.accelerations[j] : 0.;
                }
                sampled[index] = true;
            } else if (a.instant) {
                proposed[index] = vr::MotionState{};
                std::copy(a.instant->data(), a.instant->data() + 7, proposed[index].position.begin());
                sampled[index] = true;
            } else if (a.follow && a.target) {
                proposed[index] = vr::MotionState{};
                std::copy(a.target->data(), a.target->data() + 7, proposed[index].position.begin());
                sampled[index] = true;
            } else if (external_ && a.target && !reference_sent_) {
                if (!external_still_ || !fresh_hold()) { continue; }
                // The first point repeats the external controller's applied hold with zero reference speed.
                const auto &q = *held_position_;
                proposed[index] = vr::MotionState{};
                std::copy(q.data(), q.data() + 7, proposed[index].position.begin());
                sampled[index] = true;
            } else if (!a.execution && dt > 0.0 &&
                       ((a.target) || (external_ && reference_sent_ && a.direct) || std::any_of(a.motion.velocity.begin(), a.motion.velocity.end(), [](double v) { return v != 0.; }) ||
                        std::any_of(a.motion.acceleration.begin(), a.motion.acceleration.end(), [](double v) { return v != 0.; }))) {
                try {
                    std::array<double, 7> speed;
                    for (std::size_t j = 0; j < speed.size(); ++j) {
                        speed[j] = speed_scale_ *
                            std::min(velocity_[a.indices[j]], controls_.get<double>("motion.max_velocity_rad_s"));
                    }
                    std::optional<std::array<double,7>> target;
                    if (a.target) {
                        target.emplace();
                        std::copy(a.target->data(), a.target->data() + 7, target->begin());
                    }
                    const double configured_acceleration = controls_.get<double>("motion.max_acceleration_rad_s2");
                    const double acceleration = speed_scale_ * configured_acceleration;
                    const double jerk=speed_scale_*controls_.get<double>("motion.max_jerk_rad_s3");
                    // A checked impedance target may ramp to rated planning acceleration
                    // over 125 ms. Its speed, acceleration and swept collision tests still apply.
                    const double tool_jerk=(tool_only_ && impedance_) ? std::max(jerk,acceleration/.125) : jerk;
                    proposed[index] = vr::smooth_sample(a.motion,target,speed,acceleration,tool_jerk,dt,tool_only_ && impedance_);
                    sampled[index] = true;
                } catch (const std::exception &e) { detach(index, e.what(), false); }
            }
            if (sampled[index]) {
                for (std::size_t j = 0; j < 7; ++j) { next[a.indices[j]] = proposed[index].position[j]; }
            }
            if (a.follow || grip_goal_ || impedance_) {
                a.frozen_fingers.reset();
                if (a.follow) { grip_goal_ = std::clamp(1. - a.hand.trigger, 0., 1.); }
                const double closed = controls_.get<double>("gripper_closed_rad");
                const double open = controls_.get<double>("gripper_open_rad");
                const double finger = grip_goal_ ? closed + *grip_goal_ * (open - closed) : actual_[a.fingers[0]];
                unsigned touching = 0;
                if (impedance_) {
                    const auto state = measured();
                    touching = scene_.finger_contacts(state);
                    update_sim_cargo(state, a, finger, dt, touching);
                    if (cargo_offset_) { touching = 3u; }
                }
                unsigned bit = 0;
                for (const auto joint : a.fingers) {
                    const bool blocked = (touching & (1u << bit++)) && finger < actual_[joint];
                    if (blocked) { continue; }
                    const double step = std::min(velocity_[joint], controls_.get<double>("motion.max_velocity_rad_s")) * dt;
                    next[joint] = actual_[joint] + std::clamp(finger - actual_[joint], -step, step);
                }
            }
        }

        auto &arm = arms_.front();
        std::string failure;
        if (impedance_ && sim_hold_ && !sampled.front()) {
            for (std::size_t i = 0; i < 7; ++i) { next[arm.indices[i]] = (*sim_hold_)[i]; }
        }
        const bool solver_blocked = (arm.follow || arm.panel_tool) && arm.solver_collision;
        const bool path_blocked = (next != actual_ || (external_ && sampled.front())) &&
            !safe_segment(next, trajectory_time, &failure);
        // A rejected handle sample leaves desktop impedance in tool control so the
        // operator can drag back. Explicit stop, VR and planned motions keep their own exit paths.
        const bool tracking_handle = impedance_ && (tool_only_ || !external_) && arm.source == "tool" &&
                                     arm.panel_tool && !arm.execution && !arm.follow;
        if (solver_blocked || path_blocked) {
            if (tracking_handle) {
                // Reject this sample. Keep receiving handle edits and solve again from the hold.
                // A displaced arm must not be driven back through an obstacle to an old hold.
                auto hold = actual_;
                if (sim_hold_) {
                    for (std::size_t i = 0; i < 7; ++i) { hold[arm.indices[i]] = (*sim_hold_)[i]; }
                }
                if (!sim_hold_ || !safe_segment(hold, {}, nullptr)) { sim_hold_ = measured_arm(arm); }
                arm.motion = vr::MotionState{};
                std::copy_n(sim_hold_->data(), 7, arm.motion.position.begin());
                arm.target.reset();
                arm.previous_increment.setZero();
                if (path_blocked && !arm.collision_latched && arm.cancel) { arm.cancel->store(true); }
                arm.solver_collision = false;
                arm.collision_latched = true;
                arm.error = "该方向受阻，请撤回末端目标：" + (path_blocked ? failure : arm.error);
            } else {
                detach(0, path_blocked ? "路径保护：" + failure : "碰撞保护：" + arm.error,
                       solver_blocked || failure.rfind("Joint bounds:", 0) != 0);
            }
            next = actual_;
            sampled.front() = false;
        } else if (tracking_handle && arm.target && sampled.front() && arm.collision_latched) {
            arm.collision_latched = false;
            arm.error.clear();
            std_msgs::msg::String status;
            status.data = "路径已通过检查，末端直控继续跟随。";
            arm.panel_status->publish(status);
        }
        if (external_) {
            if (sampled.front() && (arm.execution || (arm.direct && (arm.target || reference_sent_)))) {
                if (!reference_sent_) { reference_origin_ = time; }
                trajectory_msgs::msg::JointTrajectoryPoint reference;
                const auto &sample = proposed.front();
                reference.positions.assign(sample.position.begin(), sample.position.end());
                reference.velocities.assign(sample.velocity.begin(), sample.velocity.end());
                reference.time_from_start = rclcpp::Duration::from_nanoseconds(
                    std::chrono::duration_cast<std::chrono::milliseconds>(time - reference_origin_).count() * 1000000);
                trajectory_output_->publish(reference);
                reference_sent_ = true;
                reference_sent_at_ = time;
            }
        } else if (impedance_) {
            trajectory_msgs::msg::JointTrajectoryPoint ref;
            if (!sim_hold_) { sim_hold_ = measured_arm(arm); }
            ref.velocities.assign(names_.size(), 0.);
            if (sampled.front()) {
                for (std::size_t i = 0; i < 7; ++i) {
                    // VR IK emits poses, planned trajectories also carry analytic velocities.
                    const double v = (arm.follow && !arm.execution && dt > 0.) ?
                        (next[arm.indices[i]] - (*sim_hold_)[i]) / dt : proposed.front().velocity[i];
                    ref.velocities[i] = std::clamp(v, -velocity_[arm.indices[i]], velocity_[arm.indices[i]]);
                    (*sim_hold_)[i] = next[arm.indices[i]];
                }
            }
            ref.positions.assign(sim_hold_->data(), sim_hold_->data()+7);
            for (auto i : arm.fingers) { ref.positions.push_back(next[i]); }
            simulation_out_->publish(ref);
        } else {
            // Simulation keeps its position controller, including in hold.
            std_msgs::msg::Float64MultiArray command;
            command.data = next;
            output_->publish(command);
        }
        for (int index = 0; index < kArmCount; ++index) {
            auto &a = arms_[index];
            if (sampled[index]) { a.motion = proposed[index]; }
            if (a.instant && (measured_arm(a) - *a.instant).cwiseAbs().maxCoeff() <=
                    runtime_.get<double>("motion.goal_joint_tolerance_rad")) {
                complete_execution(index);
            }
            if (!a.execution) {
                if (external_ && reference_sent_ && a.direct && !a.panel_tool && external_still_) {
                    const Joints setpoint = Eigen::Map<const Joints>(a.motion.position.data());
                    const bool stationary = std::all_of(a.motion.velocity.begin(), a.motion.velocity.end(),
                        [](double v) { return std::abs(v) < 1e-4; });
                    if (stationary && (!a.target || (*a.target - setpoint).cwiseAbs().maxCoeff() < 1e-4) &&
                        (measured_arm(a) - setpoint).cwiseAbs().maxCoeff() <=
                            runtime_.get<double>("motion.external_goal_joint_tolerance_rad")) {
                        a.target.reset();
                        // Rebase after releasing the stream. Residual derivatives cannot
                        // create another timed stream while no direct target is active.
                        a.motion = vr::MotionState{};
                        a.motion_initialized = false;
                        close_reference();
                    }
                }
                continue;
            }
            auto &execution = *a.execution;
            execution.elapsed = trajectory_time[index];
            if (execution.elapsed < execution.duration) { continue; }
            const double error = (measured_arm(a) - execution.endpoint).cwiseAbs().maxCoeff();
            if (!external_) {
                // A compliant contact deliberately leaves position error. The GUI action
                // acknowledges the final checked reference while the physical loop keeps it.
                if (impedance_ && a.panel_goal) { complete_execution(index); continue; }
                if (error <= runtime_.get<double>("motion.goal_joint_tolerance_rad")) { complete_execution(index); }
                continue;
            }
            // Allow the measured arm to settle after the final timed reference.
            const double settle = std::chrono::duration<double>(time - reference_origin_).count() - execution.duration;
            const double tolerance = runtime_.get<double>("motion.external_goal_joint_tolerance_rad");
            if (settle >= 0.15 && external_still_ && error <= tolerance) {
                complete_execution(index);
            } else if (settle >= runtime_.get<double>("motion.external_goal_settle_timeout_s")) {
                const std::string detail = "最大关节偏差 " + std::to_string(error) +
                    " rad，允许 " + std::to_string(tolerance) + " rad。";
                detach(index, (external_still_ ? "轨迹结束后关节未到位，" : "轨迹结束后机械臂未停稳，") + detail, false);
            }
        }
    }

    /** A stalled feedback stream still services TCP and cancels outstanding moves. */
    void heartbeat()
    {
        if (!rclcpp::ok()) { return; }
        const auto time = Clock::now();
        if (time - feedback_time_ >= std::chrono::milliseconds(runtime_.get<int>("direct.heartbeat_ms"))) {
            tick(false);
        }
        if (listing_ && time - list_time_ > std::chrono::milliseconds(runtime_.get<int>("direct.list_timeout_ms"))) {
            controller_client_->prune_pending_requests();
            listing_ = controllers_ready_ = false;
        }
        if (controller_client_ && !listing_ && controller_client_->service_is_ready() &&
            time - list_time_ >= std::chrono::milliseconds(runtime_.get<int>("direct.controller_poll_ms"))) {
            listing_ = true;
            list_time_ = time;
            controller_client_->async_send_request(std::make_shared<ListControllers::Request>(),
                [this](rclcpp::Client<ListControllers>::SharedFuture future) {
                    listing_ = controllers_ready_ = false;
                    try {
                        for (const auto &controller : future.get()->controller) {
                            if (controller.name == "right_joint_position_controller" && controller.state == "active") {
                                controllers_ready_ = true;
                            }
                        }
                        controller_time_ = Clock::now();
                    } catch (const std::exception &) { controllers_ready_ = false; }
                });
        }
        QJsonObject report{{"type", "status"}, {"schema", 2}, {"sequence", QString::number(++status_sequence_)},
            {"utc_ms", QString::number(QDateTime::currentMSecsSinceEpoch())},
            {"monotonic_ms", QString::number(std::chrono::duration_cast<std::chrono::milliseconds>(time.time_since_epoch()).count())},
            {"ready", ready()}, {"backend", "standalone_fcl"}};
        for (const auto &a : arms_) {
            publish_panel_state(a);
            const QString mode = !ready() ? "error" : a.menu_motion ? "planning" : a.homing ? "homing" :
                !a.reference ? (a.error.empty() ? "uncalibrated" : "error") : a.follow ? "following" : "detached";
            report[QString::fromStdString(a.side)] = QJsonObject{
                {"ready", ready()}, {"state", mode}, {"collision", a.collision_latched},
                {"calibrated", a.reference.has_value()}, {"executing", a.execution.has_value()},
                {"reason", QString::fromStdString(a.error)}};
        }
        report["pulse_us"] = controls_.get<int>("haptic_pulse_us");
        report["haptic_interval_ms"] = controls_.get<int>("haptic_interval_ms");
        if (path_visible_[0] != arms_[0].stored.has_value()) {
            publish_paths();
        }
        const auto encoded = QJsonDocument(report).toJson(QJsonDocument::Compact);
        std_msgs::msg::String status;
        status.data = encoded.toStdString();
        status_->publish(status);
        if (peer_ >= 0 && outgoing_.isEmpty()) {
            outgoing_ = encoded + '\n';
            outgoing_offset_ = 0;
            outgoing_time_ = time;
        }
    }
};
} // namespace arm_v2_cat

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<arm_v2_cat::RightArm>();
    rclcpp::spin(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
}
