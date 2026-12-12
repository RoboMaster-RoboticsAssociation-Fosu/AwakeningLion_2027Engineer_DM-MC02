#pragma once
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

#include <std_msgs/msg/float64.hpp>
#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QMessageBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSettings>
#include <QSlider>
#include <QString>
#include <QTabWidget>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include "gui_ros_node.hpp"
#include "pose_store.hpp"
#include <QCloseEvent>
#include <QFileDialog>
#include <QInputDialog>
#include <QScrollArea>
namespace arm_v2_cat
{
class ArmControlWindow final : public QMainWindow
{
public:
    ArmControlWindow()
    {
        setWindowTitle("arm_v2_cat GUI");
        const auto pose = config_.get<std::vector<double>>("energy.initial_pose");
        if (pose.size() != initial_energy_pose_.size()) { throw std::runtime_error("energy.initial_pose requires XYZ/RPY."); }
        std::copy(pose.begin(), pose.end(), initial_energy_pose_.begin());
        build_user_interface();
    }

    void attach_ros_node(const std::shared_ptr<GuiRosNode> & ros_node)
    {
        ros_node_ = ros_node;
        grip_pub_.reset();
        if (ros_node && ros_node->tool_only()) {
            tabs_->setCurrentIndex(2);
            for (int i : {0,1,3}) { tabs_->setTabEnabled(i,false); }
        }
        if (ros_node && ros_node->distributed_display() && !ros_node->tool_only()) {
            execution_method_->removeItem(1);
            execution_method_->setToolTip("执行经过碰撞检查和定时的规划轨迹。");
        }
        if (ros_node) { grip_pub_ = ros_node->create_publisher<std_msgs::msg::Float64>("gripper_opening", 1); }
    }

    /** Preserve the first signal that actually disarms the checked tool. */
    void revoke_live_tool(const QString & cause)
    {
        if (!live_ik_check_box_->isChecked()) { return; }
        if (ros_node_ && ros_node_->distributed_display()) {
            // Losing a display subscription withdraws local editing only.
            const QSignalBlocker blocker(live_ik_check_box_);
            live_ik_check_box_->setChecked(false);
            live_ik_timer_.stop();
            last_tool_permission_=0;
        } else { live_ik_check_box_->setChecked(false); }
        const QString prefix = ros_node_ && ros_node_->distributed_display()
            ? QStringLiteral("桌面末端编辑已暂停：") : QStringLiteral("末端直控退出：");
        QString detail = cause;
        if (ros_node_) {
            const auto observation = ros_node_->observation_notice();
            if (!observation.empty()) { detail += " ｜ " + QString::fromStdString(observation); }
            RCLCPP_WARN(ros_node_->get_logger(), "%s", (prefix + detail).toUtf8().constData());
        }
        operation_label_->setText(prefix + detail);
    }

    /** Readiness combines actual controllers, complete feedback, TF and Action discovery. */
    void update_action_server_status(bool available)
    {
        action_available_ = available;
        const bool feedback_fresh = std::chrono::steady_clock::now() - joint_state_time_ <
            std::chrono::milliseconds(config_.get<int>("common.feedback_timeout_ms"));
        const auto notice = ros_node_ ? ros_node_->observation_notice() : std::string{};
        const bool physical_tool = direct_mode_active_ && ros_node_ && ros_node_->has_observation_channel();
        const bool heartbeat = ros_node_ && ros_node_->connection_fresh();
        QString cause;
        if (!feedback_fresh) { cause = "实测关节反馈已过期"; }
        else if (!tf_available_) { cause = "末端 TF 不可用"; }
        else if (!heartbeat) { cause = "控制器状态心跳已过期"; }
        else if (!available && !physical_tool) { cause = "规划服务不可用"; }
        if (!cause.isEmpty()) {
            control_ready_ = false;
            revoke_live_tool(cause);
            live_grasp_check_box_->setChecked(false);
        } else if (!available) {
            // Physical tool dragging publishes a topic. Only Action clients require discovery here.
            live_grasp_check_box_->setChecked(false);
        }
        if (ros_node_ && ros_node_->uses_tool_permission()) {
            const auto grant=ros_node_->tool_permission();
            if (!grant || !notice.empty()) { revoke_live_tool("未取得本次运动许可"); }
            else if (grant!=last_tool_permission_ && cause.isEmpty() &&
                     control_ready_ && robot_model_loaded_ && tf_available_ && motion_controls_enabled_) {
                // Initialize the controls from measured feedback on this physical selection.
                if (ros_node_->distributed_display()) {
                    // Reattach the editing UI without emitting a motion target.
                    const QSignalBlocker blocker(live_ik_check_box_);
                    live_ik_timer_.stop();
                    copy_current_state_to_joint_targets();
                    if (!copy_current_tool_pose_to_target()) { return; }
                    live_ik_check_box_->setChecked(direct_mode_active_ && direct_source_ == "tool");
                    live_ik_timer_.stop();
                } else if (direct_mode_active_ && direct_source_ == "tool") {
                    live_ik_check_box_->setChecked(true);
                }
                last_tool_permission_=grant;
            }
        }
        if (!notice.empty()) {
            const auto message=QString::fromStdString(notice);
            connection_label_->setText(message);
            // A terminal fast frame can precede the diagnostic with the actual cause.
            if (ros_node_->uses_tool_permission() && last_tool_permission_ && !ros_node_->tool_permission()) {
                operation_label_->setText(ros_node_->distributed_display() ? message : "末端直控退出：" + message);
            }
        }
        else if (!cause.isEmpty()) { connection_label_->setText(cause); }
        else if (!control_ready_) { connection_label_->setText("等待控制器授予运动许可"); }
        else if (!available) { connection_label_->setText("末端直控可用 · 规划服务不可用"); }
        else { connection_label_->setText("已就绪"); }
        if (!feedback_fresh) { current_state_status_label_->setText("关节反馈已过期。"); }
        set_motion_controls_enabled(motion_controls_enabled_);
    }

    void update_control_ready(bool ready)
    {
        control_ready_ = ready;
        if (!control_ready_) {
            revoke_live_tool("控制器已撤销运动许可");
            live_grasp_check_box_->setChecked(false);
        }
        set_motion_controls_enabled(motion_controls_enabled_);
    }

    /** The backend is the only authority for the stored-plan flag. */
    void update_plan_available(bool available)
    {
        planned_trajectory_available_ = available;
        plan_status_label_->setText(available ? "规划：可执行" : "规划：无");
        set_motion_controls_enabled(motion_controls_enabled_);
    }

    /** Reflect the final controller's retained preference without sending a new setting request. */
    void update_collision_check(bool enabled)
    {
        const QSignalBlocker blocker(collision_check_box_);
        collision_check_box_->setChecked(enabled);
        collision_check_box_->setToolTip(enabled ?
            "直接目标通过规划场景检查。" : "直接目标避碰已关闭，仅用于当前 mock。");
    }

    /** Joint rings can revoke a live source before its pending IK result is delivered. */
    void update_direct_source(const std::string & source)
    {
        // Retained heartbeats can arrive while source selection is pending. Only an actual
        // ownership change revokes a checked live control; service failure disarms separately.
        if (source == direct_source_) { return; }
        direct_source_ = source;
        if (source != "tool") { revoke_live_tool("控制来源已切换为 " + QString::fromStdString(source)); }
        if (source != "grasp") { live_grasp_check_box_->setChecked(false); }
    }

    void update_direct_status(const std::string & message)
    {
        // The physical bridge owns the terminal cause until the next grant.
        if (ros_node_ && ros_node_->uses_tool_permission() && last_tool_permission_ &&
            !ros_node_->tool_permission() && !ros_node_->observation_notice().empty()) { return; }
        operation_label_->setText("直接控制：" + QString::fromStdString(message));
    }

    /** Refresh the current pose without changing targets or issuing commands. */
    void update_tool_pose()
    {
        if (!ros_node_ || !robot_model_loaded_) {
            return;
        }

        try {
            const auto pose = ros_node_->read_tool_pose(
                robot_model_.base_link, robot_model_.tip_link);
            tf_available_ = true;
            // Save the target's startup pose once; feedback never changes this reset reference.
            if (!initial_tool_pose_) {
                initial_tool_pose_ = pose;
                set_motion_controls_enabled(motion_controls_enabled_);
            }
            // Initialize once from TF; later feedback must not overwrite an edited target.
            const bool preview_from_feedback = ros_node_->get_parameter_or("preview_from_feedback", false);
            if (!pose_target_initialized_ && (motion_controls_enabled_ || preview_from_feedback)) {
                copy_current_tool_pose_to_target();
            }
            if (auto restored=ros_node_->take_restored()) {
                const auto &p=restored->pose.position;
                const auto &q=restored->pose.orientation;
                std::array<double,6> values{p.x,p.y,p.z};
                tf2::Matrix3x3(tf2::Quaternion(q.x,q.y,q.z,q.w)).getRPY(values[3],values[4],values[5]);
                update_pose_target_inputs(restored->header.frame_id,values);
                live_ik_timer_.stop();  // Restoring an acknowledged goal is a display operation.
            }
            current_tool_pose_label_->setText(
                QString("%1 → %2\nXYZ: %3, %4, %5 m\nRPY: %6, %7, %8 rad")
                    .arg(QString::fromStdString(robot_model_.base_link))
                    .arg(QString::fromStdString(robot_model_.tip_link))
                    .arg(pose[0], 0, 'f', config_.get<int>("gui.spin_decimals")).arg(pose[1], 0, 'f', config_.get<int>("gui.spin_decimals"))
                    .arg(pose[2], 0, 'f', config_.get<int>("gui.spin_decimals")).arg(pose[3], 0, 'f', config_.get<int>("gui.spin_decimals"))
                    .arg(pose[4], 0, 'f', config_.get<int>("gui.spin_decimals")).arg(pose[5], 0, 'f', config_.get<int>("gui.spin_decimals")));
        } catch (const tf2::TransformException &) {
            // TF can be unavailable while the model and state publishers start.
            tf_available_ = false;
            current_tool_pose_label_->setText("等待有效的末端 TF……");
        }
    }

    /** Fill one complete target snapshot, suppressing intermediate marker updates. */
    void update_pose_target_inputs(
        const std::string & frame,
        const std::array<double, 6> & pose)
    {
        const QSignalBlocker frame_blocker(target_frame_edit_);
        target_frame_edit_->setText(QString::fromStdString(frame));
        const std::array<QDoubleSpinBox *, 6> fields{
            target_x_box_, target_y_box_, target_z_box_,
            target_roll_box_, target_pitch_box_, target_yaw_box_};
        for (std::size_t index = 0; index < fields.size(); ++index) {
            const QSignalBlocker blocker(fields[index]);
            fields[index]->setValue(pose[index]);
        }
        sync_pose_target_marker();
    }

    /** Validate the whole IK result before filling named targets and synchronizing sliders. */
    void update_ik_joint_targets(const MoveArm::Result & result)
    {
        if (result.joint_names.size() != robot_model_.joint_names.size() ||
            result.joint_targets_rad.size() != result.joint_names.size())
        {
            throw std::runtime_error("IK 返回的关节集合不完整。");
        }
        std::map<std::string, double> targets;
        for (std::size_t index = 0; index < result.joint_names.size(); ++index) {
            if (!targets.emplace(result.joint_names[index], result.joint_targets_rad[index]).second) {
                throw std::runtime_error("IK 返回了重复的关节名称。");
            }
        }
        std::vector<double> ordered_targets;
        for (std::size_t index = 0; index < robot_model_.joint_names.size(); ++index) {
            const auto found = targets.find(robot_model_.joint_names[index]);
            const auto & [lower, upper] = robot_model_.joint_limits[index];
            if (found == targets.end() || !std::isfinite(found->second) ||
                found->second < lower || found->second > upper)
            {
                throw std::runtime_error("IK 返回了无效的关节目标。");
            }
            ordered_targets.push_back(found->second);
        }
        // Spin-box changes synchronize sliders under their existing signal blocker.
        // This never emits a slider drag or sends a direct-control command.
        for (std::size_t index = 0; index < ordered_targets.size(); ++index) {
            joint_target_boxes_[index]->setValue(ordered_targets[index]);
        }
    }

    /** Display the published mode, never the requested button selection. */
    void update_direct_mode(bool active)
    {
        const bool entering_direct_mode = active && !direct_mode_active_;
        direct_mode_active_ = active;
        if (!active) {
            revoke_live_tool("已退出直接模式");
            live_grasp_check_box_->setChecked(false);
        }
        joint_targets_button_->setText(
            active ? "发送直接关节目标" : "规划关节目标");
        mode_buttons_->button(active ? 1 : 0)->setChecked(true);
        if (direct_mode_switch_timer_.isActive() && active == requested_direct_mode_) {
            direct_mode_switch_timer_.stop();
        }
        // Enter direct mode at the current pose, without sending a target.
        if (entering_direct_mode) {
            copy_current_state_to_joint_targets();
        }
        set_motion_controls_enabled(motion_controls_enabled_);
        direct_mode_status_label_->setText(
            QString("当前模式：%1%2")
                .arg(active ? "直接模式" : "轨迹模式")
                .arg(direct_mode_switch_timer_.isActive() ? "（正在切换……）" : ""));
    }

    void update_robot_model(const RobotModelInfo & robot_model)
    {
        if (!robot_model.error_message.empty()) {
            current_state_status_label_->setText(
                QString("机器人描述加载失败：%1")
                    .arg(QString::fromStdString(robot_model.error_message)));
            return;
        }

        const bool model_was_loaded = robot_model_loaded_;
        robot_model_ = robot_model;
        robot_model_loaded_ = true;
        if (robot_model_.base_link == "left_base_link" || robot_model_.base_link == "right_base_link") {
            collision_check_box_->setEnabled(false);
            collision_check_box_->setToolTip("双臂与夹爪统一进行碰撞检查。");
        }

        if (!model_was_loaded) {
            create_joint_widgets_from_model();
        }

        target_frame_edit_->setText(
            QString::fromStdString(robot_model_.base_link));
        end_effector_link_edit_->setText(
            QString::fromStdString(robot_model_.tip_link));
        current_state_status_label_->setText(
            "已从 /robot_description 载入机械臂模型。");
        sync_energy_target();
    }

    void update_joint_state(const JointState::SharedPtr message)
    {
        if (message->name.size() != message->position.size()) { return; }
        std::map<std::string, double> snapshot;
        for (std::size_t index = 0; index < message->name.size(); ++index) {
            if (!std::isfinite(message->position[index]) ||
                !snapshot.emplace(message->name[index], message->position[index]).second) { return; }
        }
        if (robot_model_loaded_) {
            for (const auto & name : robot_model_.joint_names) {
                if (!snapshot.count(name)) { return; }
            }
            joint_state_time_ = std::chrono::steady_clock::now();
        }
        const auto finger = snapshot.find("right_link_009_1_joint");
        const auto other = snapshot.find("right_link_009_2_joint");
        if (finger != snapshot.end() && other != snapshot.end()) {
            const double percent = std::clamp(50.0 + 25.0 * (finger->second + other->second) / 0.261799387799, 0.0, 100.0);
            grip_actual_->setText(QString("实测 %1%").arg(percent, 0, 'f', 1));
            if (!grip_->hasFocus() && !grip_->underMouse()) {
                const QSignalBlocker block(grip_); grip_->setValue(percent);
            }
            grip_->setEnabled(grip_pub_ && grip_pub_->get_subscription_count() > 0);
        }
        latest_joint_positions_ = std::move(snapshot);

        if (!robot_model_loaded_) {
            current_state_status_label_->setText(
                "已收到 /joint_states，正在等待 /robot_description……");
            return;
        }

        bool all_arm_joints_received = true;

        for (std::size_t index = 0; index < robot_model_.joint_names.size(); ++index) {
            const auto position =
                latest_joint_positions_.find(robot_model_.joint_names[index]);

            if (position == latest_joint_positions_.end()) {
                current_joint_labels_[index]->setText("--");
                all_arm_joints_received = false;
                continue;
            }

            current_joint_labels_[index]->setText(
                QString("%1 rad")
                    .arg(position->second, 0, 'f', config_.get<int>("gui.spin_decimals")));
        }

        current_state_status_label_->setText(
            all_arm_joints_received ?
            "已收到当前关节反馈。" :
            "正在等待完整的关节状态……");
    }

    /** Fill a whole energy pose from RViz before issuing one synchronized scene update. */
    void update_energy_target_inputs(const std::string & frame, const std::array<double, 6> & pose)
    {
        if (!robot_model_loaded_ || frame != robot_model_.base_link) { return; }
        for (std::size_t index = 0; index < energy_fields_.size(); ++index) {
            const QSignalBlocker blocker(energy_fields_[index]);
            energy_fields_[index]->setValue(pose[index]);
        }
        sync_energy_target();
    }

    /** Close disarms live sources and requests cancellation before the ROS event loop is removed. */
    void closeEvent(QCloseEvent * event) override
    {
        live_ik_check_box_->setChecked(false);
        live_grasp_check_box_->setChecked(false);
        live_ik_timer_.stop();
        live_grasp_timer_.stop();
        ++live_ik_generation_;
        if (ros_node_) {
#ifdef ARM_VR_STANDALONE_UI
            if (!ros_node_->shutdown_pending()) { ros_node_->select_direct_source("joint", [](bool) {}); }
#else
            ros_node_->select_direct_source("joint", [](bool) {});
#endif
            ros_node_->cancel_motion([](bool, const std::string &) {});
            ros_node_->hide_energy_target();
        }
        QMainWindow::closeEvent(event);
    }

private:
    std::shared_ptr<GuiRosNode> ros_node_;
    std::map<std::string, double> latest_joint_positions_;
    RobotModelInfo robot_model_;
    bool robot_model_loaded_{false};
    bool direct_mode_active_{false};
    bool requested_direct_mode_{false};
    QTimer direct_mode_switch_timer_;
    bool control_ready_{false}, action_available_{false}, tf_available_{false};
    std::string direct_source_{"joint"};
    std::chrono::steady_clock::time_point joint_state_time_{};

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr grip_pub_;
    QDoubleSpinBox *grip_{nullptr};
    QLabel *grip_actual_{nullptr};
    QLabel * connection_label_{nullptr};
    QLabel * current_state_status_label_{nullptr};
    QLabel * operation_label_{nullptr};
    QLabel * direct_mode_status_label_{nullptr};
    QLabel * current_tool_pose_label_{nullptr};
    QLabel * plan_status_label_{nullptr};
    QGridLayout * current_joint_layout_{nullptr};
    std::vector<QLabel *> current_joint_labels_;

    QLineEdit * named_state_edit_{nullptr};
    QComboBox * named_state_list_{nullptr};
    QPushButton * save_state_button_{nullptr};
    QPushButton * delete_state_button_{nullptr};
    QPushButton * rename_state_button_{nullptr};
    QPushButton * update_state_button_{nullptr};
    QPushButton * import_state_button_{nullptr};
    QPushButton * export_state_button_{nullptr};
    std::map<QString, QVariantMap> saved_states_;
    QFormLayout * joint_target_layout_{nullptr};
    std::vector<QDoubleSpinBox *> joint_target_boxes_;
    std::vector<QSlider *> joint_sliders_;

    QLineEdit * target_frame_edit_{nullptr};
    QLineEdit * end_effector_link_edit_{nullptr};
    QDoubleSpinBox * target_x_box_{nullptr};
    QDoubleSpinBox * target_y_box_{nullptr};
    QDoubleSpinBox * target_z_box_{nullptr};
    QDoubleSpinBox * target_roll_box_{nullptr};
    QDoubleSpinBox * target_pitch_box_{nullptr};
    QDoubleSpinBox * target_yaw_box_{nullptr};
    QDoubleSpinBox * position_tolerance_box_{nullptr};
    QDoubleSpinBox * orientation_tolerance_box_{nullptr};
    QCheckBox * position_only_check_box_{nullptr};
    QCheckBox * live_ik_check_box_{nullptr};
    QTimer live_ik_timer_;
    // Invalidate in-flight direct IK on mode, frame, link or constraint changes.
    std::uint64_t live_ik_generation_{0};
    bool pose_target_initialized_{false};
    // Startup TF snapshot for resetting only the draggable grasp target.
    std::optional<std::array<double, 6>> initial_tool_pose_;
    QPushButton * reset_target_button_{nullptr};

    QPushButton * execute_plan_button_{nullptr};
    QComboBox * execution_method_{nullptr};
    QPushButton * stop_button_{nullptr};
    QPushButton * clear_plan_button_{nullptr};
    bool stop_requested_{false};
    bool executing_{false};
    bool planned_trajectory_available_{false};
    bool motion_controls_enabled_{true};
    QTabWidget *tabs_{nullptr};
    uint64_t last_tool_permission_{0};
    QButtonGroup * mode_buttons_{nullptr};
    QPushButton * named_state_button_{nullptr};
    QPushButton * joint_targets_button_{nullptr};
    QPushButton * pose_button_{nullptr};
    QPushButton * ik_button_{nullptr};
    QDoubleSpinBox * velocity_box_{nullptr};
    QDoubleSpinBox * acceleration_box_{nullptr};
    QCheckBox * collision_check_box_{nullptr};
    QCheckBox * energy_enabled_box_{nullptr};
    QCheckBox * live_grasp_check_box_{nullptr};
    QCheckBox * fixed_pregrasp_box_{nullptr};
    std::array<QDoubleSpinBox *, 6> energy_fields_{};
    QDoubleSpinBox * approach_pitch_box_{nullptr};
    QDoubleSpinBox * pregrasp_min_box_{nullptr};
    QDoubleSpinBox * pregrasp_max_box_{nullptr};
    QPushButton * grasp_plan_button_{nullptr};
    QLabel * grasp_result_label_{nullptr};
    QTimer live_grasp_timer_;
    std::optional<MoveArm::Result> grasp_reference_;
    Settings config_{"runtime.yaml"}, kinematics_{"kinematics.yaml"};
    std::array<double, 6> initial_energy_pose_{};
    QDoubleSpinBox * approach_tolerance_box_{nullptr}, * displacement_weight_box_{nullptr};

    void build_user_interface()
    {
        auto * central_widget = new QWidget(this);
        auto * layout = new QVBoxLayout(central_widget);

        connection_label_ = new QLabel("正在检查 /move_arm Action 服务……");
        connection_label_->setAlignment(Qt::AlignCenter);
        layout->addWidget(connection_label_);

        // One exclusive, horizontal mode selector; /direct_mode confirms its selection.
        mode_buttons_ = new QButtonGroup(this);
        auto * mode_row = new QHBoxLayout();
        mode_row->setSpacing(0);
        for (int index = 0; index < 2; ++index) {
            auto * button = new QPushButton(index == 0 ? "轨迹" : "直接");
            button->setCheckable(true);
            button->setEnabled(false);
            button->setToolTip(index == 0 ? "使用轨迹规划控制。" : "使用 mock 关节直接控制。");
            button->setStyleSheet(
                "QPushButton { padding: 6px 24px; border: 1px solid #888; }"
                "QPushButton:checked { background: #3977b8; color: white; }");
            mode_buttons_->addButton(button, index);
            mode_row->addWidget(button);
        }
        direct_mode_status_label_ = new QLabel("等待控制模式状态……");
        mode_row->addSpacing(12);
        mode_row->addWidget(direct_mode_status_label_, 1);
        layout->addLayout(mode_row);

        // A rejected switch may publish no new status; do not leave the UI locked.
        direct_mode_switch_timer_.setSingleShot(true);
        direct_mode_switch_timer_.setInterval(config_.get<int>("gui.mode_timeout_ms"));
        QObject::connect(
            &direct_mode_switch_timer_, &QTimer::timeout,
            [this]() {
                report_direct_mode_failure("未收到模式切换确认，请重试。");
            });
        QObject::connect(
            mode_buttons_, &QButtonGroup::idClicked,
            [this](int mode) {
                if ((mode == 1) != direct_mode_active_) {
                    request_direct_mode(mode == 1);
                }
            });

        auto *grip_row = new QHBoxLayout();
        grip_row->addWidget(new QLabel("夹爪开度"));
        grip_ = new QDoubleSpinBox(); grip_->setObjectName("gripperOpening");
        grip_->setRange(0., 100.); grip_->setDecimals(1); grip_->setSingleStep(5.);
        grip_->setSuffix("%"); grip_->setKeyboardTracking(false); grip_->setEnabled(false);
        grip_row->addWidget(grip_); grip_actual_ = new QLabel("等待反馈");
        grip_row->addWidget(grip_actual_); grip_row->addStretch(); layout->addLayout(grip_row);
        connect(grip_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double percent) {
            if (grip_pub_) { std_msgs::msg::Float64 cmd; cmd.data = percent / 100.; grip_pub_->publish(cmd); }
        });
        layout->addWidget(create_current_state_group());
        layout->addWidget(create_target_tabs(), 1);
        auto * tuning = new QHBoxLayout();
        velocity_box_ = create_spin_box(config_.get<double>("gui.scale_min"), 1.0, config_.get<double>("motion.velocity_scale"), "");
        acceleration_box_ = create_spin_box(config_.get<double>("gui.scale_min"), 1.0, config_.get<double>("motion.acceleration_scale"), "");
        velocity_box_->setObjectName("velocity_scale");
        acceleration_box_->setObjectName("acceleration_scale");
        tuning->addWidget(new QLabel("速度比例"));
        tuning->addWidget(velocity_box_);
        tuning->addWidget(new QLabel("加速度比例"));
        tuning->addWidget(acceleration_box_);
        collision_check_box_ = new QCheckBox("避碰");
        collision_check_box_->setChecked(config_.get<bool>("direct.collision_check"));
        collision_check_box_->setToolTip("直接目标通过规划场景检查；关闭仅适用于当前 mock。");
        tuning->addWidget(collision_check_box_);
        plan_status_label_ = new QLabel("规划：无");
        plan_status_label_->setObjectName("plan_status");
        tuning->addWidget(plan_status_label_, 1);
        layout->addLayout(tuning);
        QObject::connect(collision_check_box_, &QCheckBox::toggled, [this](bool enabled) {
            if (!ros_node_) { return; }
            ros_node_->set_collision_check(enabled, [this, enabled](bool success) {
                if (!success) {
                    const QSignalBlocker blocker(collision_check_box_);
                    collision_check_box_->setChecked(!enabled);
                    operation_label_->setText("避碰设置失败。");
                }
            });
        });

        execution_method_ = new QComboBox();
        execution_method_->setObjectName("execution_method");
        execution_method_->addItems({"轨迹", "立即"});
        execution_method_->setToolTip("轨迹：执行完整规划；立即：mock 直接跳到已规划轨迹的终点。");
        execute_plan_button_ = new QPushButton("执行");
        execute_plan_button_->setEnabled(false);
        execute_plan_button_->setToolTip(
            "按所选方式应用最近一次成功规划；使用保存的轨迹或其终点。");
        clear_plan_button_ = new QPushButton("取消规划");
        clear_plan_button_->setEnabled(false);
        clear_plan_button_->setToolTip("清除已保存的轨迹及 RViz 预览，需要重新规划后才能执行。");
        stop_button_ = new QPushButton("停止");
        stop_button_->setEnabled(false);
        stop_button_->setToolTip("停止轨迹执行，或关闭末端直控以停止发送新目标。");
        auto * execution_controls = new QHBoxLayout();
        execution_controls->addWidget(execution_method_);
        execution_controls->addWidget(execute_plan_button_);
        execution_controls->addWidget(clear_plan_button_);
        execution_controls->addWidget(stop_button_);
        layout->addLayout(execution_controls);
        QObject::connect(
            stop_button_, &QPushButton::clicked,
            [this]() {
                if (live_ik_check_box_->isChecked() || live_grasp_check_box_->isChecked()) {
                    live_ik_check_box_->setChecked(false);
                    live_grasp_check_box_->setChecked(false);
                    return;
                }
                stop_requested_ = true;
                stop_button_->setEnabled(false);
                operation_label_->setText("正在停止执行……");
                ros_node_->cancel_motion([this](bool accepted, const std::string & message) {
                    // Ignore an acknowledgement that arrives after the terminal Action result.
                    if (motion_controls_enabled_) {
                        return;
                    }
                    operation_label_->setText(QString::fromStdString(message));
                    if (!accepted) {
                        stop_requested_ = false;
                        stop_button_->setEnabled(true);
                    }
                });
            });
        QObject::connect(
            execute_plan_button_, &QPushButton::clicked,
            [this]() {
                MoveArm::Goal goal;
                const bool immediate = execution_method_->currentIndex() == 1;
                goal.goal_type = immediate ?
                    MoveArm::Goal::GOAL_APPLY_PLAN_END : MoveArm::Goal::GOAL_EXECUTE_PLAN;
                submit_goal(goal, immediate ? "正在应用规划终点……" : "正在执行已规划轨迹……");
            });

        QObject::connect(
            clear_plan_button_, &QPushButton::clicked,
            [this]() {
                MoveArm::Goal goal;
                goal.goal_type = MoveArm::Goal::GOAL_CLEAR_PLAN;
                submit_goal(goal, "正在取消规划……");
            });

        operation_label_ = new QLabel("当前未发送任何运动命令。");
        operation_label_->setObjectName("operation");
        operation_label_->setAlignment(Qt::AlignCenter);
        operation_label_->setWordWrap(true);
        layout->addWidget(operation_label_);

        setCentralWidget(central_widget);
        resize(config_.get<int>("gui.window_width"), config_.get<int>("gui.window_height"));
        set_motion_controls_enabled(true);
    }

    /**
     * Materialize joint-specific controls once the runtime model is available.
     * Both planning and direct targets pair these values with URDF joint names.
     */
    void create_joint_widgets_from_model()
    {
        current_joint_labels_.clear();
        joint_target_boxes_.clear();

        for (const auto & joint_name : robot_model_.joint_names) {
            auto * current_value_label = new QLabel("--");
            // Both controls use the copied runtime URDF position limits.
            const auto & [lower, upper] =
                robot_model_.joint_limits[joint_target_boxes_.size()];
            // Continuous joints retain unrestricted physical position. The slider below is a movable
            // one-turn input window; the numeric input can select another winding explicitly.
            const bool continuous = !std::isfinite(lower) || !std::isfinite(upper);
            auto * target_box = create_spin_box(continuous ? -std::numeric_limits<double>::max() : lower,
                continuous ? std::numeric_limits<double>::max() : upper,
                config_.get<double>("gui.initial_joint_target_rad"), " rad");
            const QString displayed_joint_name =
                QString::fromStdString(joint_name);

            // Three name/value pairs per row keep state readable without a tall single column.
            const int state_index = static_cast<int>(current_joint_labels_.size());
            const int row = state_index / 3;
            const int column = (state_index % 3) * 2;
            current_joint_layout_->addWidget(new QLabel(displayed_joint_name), row, column);
            current_joint_layout_->addWidget(current_value_label, row, column + 1);
            current_joint_layout_->setColumnStretch(column + 1, 1);
            // Integer resolution and step sizes are GUI policy, independent of physical limits.
            const int units = config_.get<int>("gui.slider_units_per_rad");
            auto * slider = new QSlider(Qt::Horizontal);
            slider->setRange(
                qRound((continuous ? -M_PI : target_box->minimum()) * units),
                qRound((continuous ? M_PI : target_box->maximum()) * units));
            slider->setProperty("angle_center", 0.0);
            slider->setSingleStep(qRound(config_.get<double>("gui.slider_step_rad") * units));
            slider->setPageStep(qRound(config_.get<double>("gui.slider_page_rad") * units));
            slider->setValue(qRound(target_box->value() * units));
            auto * target_row = new QHBoxLayout();
            target_row->addWidget(slider, 1);
            target_row->addWidget(target_box);
            joint_target_layout_->addRow(displayed_joint_name, target_row);
            const int index = static_cast<int>(joint_target_boxes_.size());
            QObject::connect(
                target_box, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
                [slider, units, continuous](double value) {
                    const QSignalBlocker blocker(slider);
                    double center = continuous ? slider->property("angle_center").toDouble() : 0.0;
                    if (continuous && std::abs(value-center)>M_PI) {
                        center=value; slider->setProperty("angle_center", center);
                    }
                    slider->setValue(qRound((value-center) * units));
                });
            QObject::connect(
                slider, &QSlider::valueChanged,
                [this, target_box, slider, index, units, continuous](int value) {
                    target_box->setValue((continuous ? slider->property("angle_center").toDouble() : 0.0)
                        + value / static_cast<double>(units));
                    if (direct_mode_active_ && !direct_mode_switch_timer_.isActive()) {
                        send_joint_targets_goal(index);
                    }
                });
            if (continuous) {
                QObject::connect(slider, &QSlider::sliderReleased, [slider, target_box]() {
                    const QSignalBlocker blocker(slider);
                    slider->setProperty("angle_center", target_box->value()); slider->setValue(0);
                });
            }
            QObject::connect(target_box, &QDoubleSpinBox::editingFinished, [this, index]() {
                if (direct_mode_active_) { send_joint_targets_goal(index); }
            });
            target_box->setObjectName(QString("joint_%1").arg(index));
            slider->setObjectName(QString("slider_%1").arg(index));
            joint_sliders_.push_back(slider);
            current_joint_labels_.push_back(current_value_label);
            joint_target_boxes_.push_back(target_box);
        }
    }

    QGroupBox * create_current_state_group()
    {
        auto * group = new QGroupBox("关节状态");
        auto * layout = new QVBoxLayout(group);
        current_joint_layout_ = new QGridLayout();
        layout->addLayout(current_joint_layout_);

        current_state_status_label_ = new QLabel("等待 /joint_states……");
        auto * copy_current_button = new QPushButton("复制当前");
        copy_current_button->setToolTip("将当前关节状态填入关节目标。");
        auto * state_actions = new QHBoxLayout();
        state_actions->addWidget(current_state_status_label_, 1);
        state_actions->addWidget(copy_current_button);
        layout->addLayout(state_actions);

        QObject::connect(
            copy_current_button,
            &QPushButton::clicked,
            [this]() {
                copy_current_state_to_joint_targets();
            });

        return group;
    }

    QTabWidget * create_target_tabs()
    {
        auto * tabs = tabs_ = new QTabWidget();
        // Each page scrolls independently; a tall form must not force every tab and window taller.
        const std::array<std::pair<QWidget *, QString>, 4> pages{{
            {create_named_state_tab(), "命名姿态"},
            {create_joint_targets_tab(), "关节目标"},
            {create_pose_tab(), "末端"},
            {create_grasp_tab(), "抓取"}}};
        for (const auto & [page, title] : pages) {
            auto * scroll = new QScrollArea();
            scroll->setWidgetResizable(true);
            scroll->setFrameShape(QFrame::NoFrame);
            scroll->setWidget(page);
            tabs->addTab(scroll, title);
        }
        return tabs;
    }

    QWidget * create_named_state_tab()
    {
        auto * tab = new QWidget();
        auto * layout = new QFormLayout(tab);

        named_state_list_ = new QComboBox();
        named_state_list_->setObjectName("saved_poses");
        named_state_list_->addItem("initial");
        // User poses are persistent snapshots, separate from the model's built-in SRDF state.
        saved_states_ = PoseStore::load();
        for (const auto & [name, joints] : saved_states_) {
            named_state_list_->addItem(name);
        }
        named_state_button_ = new QPushButton("规划命名姿态");
        named_state_edit_ = new QLineEdit();
        named_state_edit_->setObjectName("pose_name");
        named_state_edit_->setPlaceholderText("输入新姿态名称");
        save_state_button_ = new QPushButton("保存当前");
        save_state_button_->setEnabled(false);
        save_state_button_->setToolTip("保存当前实际关节状态；重启后仍可选择，已有名称不会被覆盖。");
        auto * save_row = new QHBoxLayout();
        save_row->addWidget(named_state_edit_, 1);
        save_row->addWidget(save_state_button_);
        delete_state_button_ = new QPushButton("删除");
        delete_state_button_->setEnabled(false);
        delete_state_button_->setToolTip("删除所选的已保存姿态；内置 initial 保留。");
        auto * saved_row = new QHBoxLayout();
        saved_row->addWidget(named_state_list_, 1);
        saved_row->addWidget(delete_state_button_);
        layout->addRow("已保存", saved_row);
        QObject::connect(named_state_list_, &QComboBox::currentTextChanged,
            [this](const QString & name) {
                const bool editable = motion_controls_enabled_ &&
                    !direct_mode_switch_timer_.isActive() && saved_states_.count(name);
                delete_state_button_->setEnabled(editable);
                rename_state_button_->setEnabled(editable);
                update_state_button_->setEnabled(editable);
            });
        QObject::connect(delete_state_button_, &QPushButton::clicked, [this]() {
            delete_selected_named_state();
        });
        layout->addRow(named_state_button_);
        layout->addRow("新名称", save_row);
        auto * manage_row = new QHBoxLayout();
        rename_state_button_ = new QPushButton("改名");
        update_state_button_ = new QPushButton("更新");
        import_state_button_ = new QPushButton("导入");
        export_state_button_ = new QPushButton("导出");
        for (auto * button : {rename_state_button_, update_state_button_,
            import_state_button_, export_state_button_}) { manage_row->addWidget(button); }
        layout->addRow(manage_row);
        QObject::connect(rename_state_button_, &QPushButton::clicked, [this]() { rename_named_state(); });
        QObject::connect(update_state_button_, &QPushButton::clicked, [this]() { save_current_named_state(true); });
        QObject::connect(import_state_button_, &QPushButton::clicked, [this]() { import_named_states(); });
        QObject::connect(export_state_button_, &QPushButton::clicked, [this]() {
            const auto path = QFileDialog::getSaveFileName(this, "导出姿态", "poses.json", "JSON (*.json)");
            if (path.isEmpty()) { return; }
            try {
                PoseStore::export_file(path, saved_states_);
                operation_label_->setText("姿态已导出：" + path);
            } catch (const std::exception & e) { operation_label_->setText(QString::fromUtf8(e.what())); }
        });
        QObject::connect(save_state_button_, &QPushButton::clicked, [this]() {
            save_current_named_state();
        });

        QObject::connect(
            named_state_button_,
            &QPushButton::clicked,
            [this]() {
                send_named_state_goal();
            });

        return tab;
    }

    QWidget * create_joint_targets_tab()
    {
        auto * tab = new QWidget();
        auto * layout = new QVBoxLayout(tab);
        joint_target_layout_ = new QFormLayout();
        layout->addLayout(joint_target_layout_);

        joint_targets_button_ = new QPushButton("规划关节目标");
        joint_targets_button_->setObjectName("joint_action");
        layout->addWidget(joint_targets_button_);

        QObject::connect(
            joint_targets_button_,
            &QPushButton::clicked,
            [this]() {
                send_joint_targets_goal();
            });

        return tab;
    }

    QWidget * create_pose_tab()
    {
        auto * tab = new QWidget();
        auto * layout = new QFormLayout(tab);

        current_tool_pose_label_ = new QLabel("等待末端 TF……");
        layout->addRow("当前末端位姿", current_tool_pose_label_);
        auto * copy_pose_button = new QPushButton("复制当前末端位姿到目标");
        copy_pose_button->setToolTip("填入当前位姿，规划和执行仍需单独点击。");
        layout->addRow(copy_pose_button);
        QObject::connect(copy_pose_button, &QPushButton::clicked, [this]() {
            copy_current_tool_pose_to_target();
        });

        target_frame_edit_ = new QLineEdit();
        target_frame_edit_->setPlaceholderText("等待 robot_description");
        end_effector_link_edit_ = new QLineEdit();
        end_effector_link_edit_->setPlaceholderText("等待 robot_description");

        const auto preview = config_.get<std::vector<double>>("gui.initial_pose_target");
        if (preview.size() != 6) { throw std::runtime_error("gui.initial_pose_target requires XYZ/RPY."); }
        target_x_box_ = create_spin_box(-config_.get<double>("gui.cartesian_limit_m"), config_.get<double>("gui.cartesian_limit_m"), preview[0], " m");
        target_y_box_ = create_spin_box(-config_.get<double>("gui.cartesian_limit_m"), config_.get<double>("gui.cartesian_limit_m"), preview[1], " m");
        target_z_box_ = create_spin_box(-config_.get<double>("gui.cartesian_limit_m"), config_.get<double>("gui.cartesian_limit_m"), preview[2], " m");
        target_roll_box_ = create_spin_box(-config_.get<double>("gui.rotation_limit_rad"), config_.get<double>("gui.rotation_limit_rad"), preview[3], " rad");
        target_pitch_box_ = create_spin_box(-config_.get<double>("gui.rotation_limit_rad"), config_.get<double>("gui.rotation_limit_rad"), preview[4], " rad");
        target_yaw_box_ = create_spin_box(-config_.get<double>("gui.rotation_limit_rad"), config_.get<double>("gui.rotation_limit_rad"), preview[5], " rad");

        // Zero uses the active planning backend's configured tolerance.
        position_tolerance_box_ = create_spin_box(0.0, config_.get<double>("gui.pose_position_tolerance_max_m"), kinematics_.get<double>("arm.goal_position_tolerance_m"), " m");
        orientation_tolerance_box_ = create_spin_box(0.0, config_.get<double>("gui.pose_orientation_tolerance_max_rad"), kinematics_.get<double>("arm.goal_orientation_tolerance_rad"), " rad");

        position_only_check_box_ = new QCheckBox("仅位置");
        position_only_check_box_->setToolTip(
            "勾选后仅使用 XYZ；末端姿态由规划结果决定。");
        pose_button_ = new QPushButton("规划末端 Pose");
        ik_button_ = new QPushButton("计算 IK");
        ik_button_->setToolTip("只求解各轴角度；不会驱动机械臂，也不会生成轨迹。");

        layout->addRow("目标坐标系", target_frame_edit_);
        layout->addRow("末端 link", end_effector_link_edit_);
        auto * pose_grid = new QGridLayout();
        const std::array<QDoubleSpinBox *, 6> pose_fields{
            target_x_box_, target_y_box_, target_z_box_, target_roll_box_, target_pitch_box_, target_yaw_box_};
        const std::array<QString, 6> pose_names{"X", "Y", "Z", "Roll", "Pitch", "Yaw"};
        for (int index = 0; index < 6; ++index) {
            pose_grid->addWidget(new QLabel(pose_names[index]), index / 3, (index % 3) * 2);
            pose_grid->addWidget(pose_fields[index], index / 3, (index % 3) * 2 + 1);
            pose_fields[index]->setObjectName(QString("pose_%1").arg(index));
        }
        layout->addRow(pose_grid);
        layout->addRow(position_only_check_box_);
        live_ik_check_box_ = new QCheckBox("末端直控");
        live_ik_check_box_->setObjectName("live_tool");
        live_ik_check_box_->setEnabled(false);
        live_ik_check_box_->setToolTip("直接模式下，拖动末端目标或修改位姿即可通过 IK 驱动机械臂。");
        layout->addRow(live_ik_check_box_);
        reset_target_button_ = new QPushButton("复位目标");
        reset_target_button_->setEnabled(false);
        reset_target_button_->setToolTip("关闭末端直控，将夹取目标的位置和姿态恢复到启动时的初始位姿。");
        layout->addRow(reset_target_button_);
        QObject::connect(reset_target_button_, &QPushButton::clicked, [this]() {
            if (!initial_tool_pose_) {
                return;
            }
            // Disarm first so reset cannot schedule a solve or apply an in-flight result.
            live_ik_check_box_->setChecked(false);
            live_grasp_check_box_->setChecked(false);
            ++live_ik_generation_;
            end_effector_link_edit_->setText(QString::fromStdString(robot_model_.tip_link));
            update_pose_target_inputs(robot_model_.base_link, *initial_tool_pose_);
            operation_label_->setText("夹取目标已复位。");
        });
        layout->addRow("位置容差（0 = 后端默认）", position_tolerance_box_);
        layout->addRow("姿态容差（0 = 后端默认）", orientation_tolerance_box_);
        layout->addRow(ik_button_);
        layout->addRow(pose_button_);

        // One pending timer holds the latest edited target; never queue every mouse event.
        live_ik_timer_.setSingleShot(true);
        live_ik_timer_.setInterval(0);
        QObject::connect(&live_ik_timer_, &QTimer::timeout, [this]() {
            if (!live_ik_check_box_->isChecked() || !direct_mode_active_) {
                return;
            }
            if (!motion_controls_enabled_) {
                live_ik_timer_.start();
                return;
            }
            if (end_effector_link_edit_->text().trimmed() != QString::fromStdString(robot_model_.tip_link)) {
                live_ik_check_box_->setChecked(false);
                operation_label_->setText("末端直控已停止：控制点必须是固定抓取中心 tool0。");
                return;
            }
            ros_node_->send_follow_target(read_pose_target_inputs(), position_only_check_box_->isChecked(), true,
                position_tolerance_box_->value(), orientation_tolerance_box_->value());
        });
        QObject::connect(live_ik_check_box_, &QCheckBox::toggled, [this](bool active) {
            if (active && end_effector_link_edit_->text().trimmed() != QString::fromStdString(robot_model_.tip_link)) {
                const QSignalBlocker blocker(live_ik_check_box_);
                live_ik_check_box_->setChecked(false);
                operation_label_->setText("末端直控使用固定抓取中心 tool0，请先选择该 TCP。");
                return;
            }
            ++live_ik_generation_;
            live_ik_timer_.stop();
            if (active) {
                // Arming aligns the marker with feedback but does not issue a motion target.
                live_grasp_check_box_->setChecked(false);
                if (!control_ready_ || (!ros_node_->distributed_display() && !copy_current_tool_pose_to_target())) {
                    const QSignalBlocker blocker(live_ik_check_box_);
                    live_ik_check_box_->setChecked(false);
                } else {
                    live_ik_timer_.stop();
                    if (ros_node_->distributed_display() && direct_source_ == "tool") {
                        operation_label_->setText("已同步派上的末端直控");
                        set_motion_controls_enabled(motion_controls_enabled_);
                        return;
                    }
                    ros_node_->select_direct_source("tool", [this](bool selected) {
                        if (!selected) { revoke_live_tool("末端控制源暂不可用"); }
                        operation_label_->setText(selected ? "末端直控已开启，拖动目标开始控制。" : "末端直控开启失败。");
                    });
                }
            } else {
                if (ros_node_) { ros_node_->send_follow_target(read_pose_target_inputs(), position_only_check_box_->isChecked(), false); }
                if (ros_node_ && direct_source_ == "tool") {
                    ros_node_->select_direct_source("joint", [](bool) {});
                }
                operation_label_->setText("末端直控已关闭。");
            }
            set_motion_controls_enabled(motion_controls_enabled_);
        });

        // Retain RPY values while disabling inputs and controls that no longer constrain the goal.
        QObject::connect(position_only_check_box_, &QCheckBox::toggled, [this](bool enabled) {
            ++live_ik_generation_;
            for (auto * field : {target_roll_box_, target_pitch_box_, target_yaw_box_,
                                orientation_tolerance_box_})
            {
                field->setEnabled(!enabled);
            }
            pose_button_->setText(enabled ? "规划末端位置" : "规划末端 Pose");
            sync_pose_target_marker();
        });

        // Edits refresh the marker; direct IK is scheduled only while explicitly armed.
        for (auto * field : {target_x_box_, target_y_box_, target_z_box_,
                            target_roll_box_, target_pitch_box_, target_yaw_box_})
        {
            QObject::connect(field, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
                [this](double) { sync_pose_target_marker(); });
        }
        for (auto * field : {target_frame_edit_, end_effector_link_edit_}) {
            QObject::connect(field, &QLineEdit::editingFinished, [this]() {
                ++live_ik_generation_;
                sync_pose_target_marker();
            });
        }

        QObject::connect(ik_button_, &QPushButton::clicked, [this]() {
            send_pose_goal(true);
        });
        QObject::connect(
            pose_button_,
            &QPushButton::clicked,
            [this]() {
                send_pose_goal();
            });

        return tab;
    }

    /** A compact object form owns only object geometry; the backend owns grasp computation and planning. */
    QWidget * create_grasp_tab()
    {
        auto * tab = new QWidget();
        auto * layout = new QVBoxLayout(tab);
        auto * switches = new QHBoxLayout();
        energy_enabled_box_ = new QCheckBox("启用抓取场景");
        energy_enabled_box_->setObjectName("energy_enabled");
        energy_enabled_box_->setToolTip("显示可拖动的能量机关，并加入规划碰撞场景。");
        live_grasp_check_box_ = new QCheckBox("抓取直控");
        live_grasp_check_box_->setObjectName("live_grasp");
        live_grasp_check_box_->setToolTip("直接模式下按选定抓取方向跟随物体；拖动关节会关闭。");
        switches->addWidget(energy_enabled_box_);
        switches->addWidget(live_grasp_check_box_);
        switches->addStretch();
        layout->addLayout(switches);
        auto * fields = new QGridLayout();
        const std::array<QString, 6> names{"X", "Y", "Z", "Roll", "Pitch", "Yaw"};
        for (int index = 0; index < 6; ++index) {
            energy_fields_[index] = create_spin_box(
                -config_.get<double>(index < 3 ? "gui.cartesian_limit_m" : "gui.rotation_limit_rad"),
                config_.get<double>(index < 3 ? "gui.cartesian_limit_m" : "gui.rotation_limit_rad"), initial_energy_pose_[index],
                index < 3 ? " m" : " rad");
            energy_fields_[index]->setObjectName(QString("energy_%1").arg(index));
            fields->addWidget(new QLabel(names[index]), index / 3, (index % 3) * 2);
            fields->addWidget(energy_fields_[index], index / 3, (index % 3) * 2 + 1);
            QObject::connect(energy_fields_[index], QOverload<double>::of(&QDoubleSpinBox::valueChanged),
                [this](double) { sync_energy_target(); });
        }
        layout->addLayout(fields);
        auto * form = new QFormLayout();
        approach_pitch_box_ = create_spin_box(-config_.get<double>("gui.approach_limit_deg"), config_.get<double>("gui.approach_limit_deg"), config_.get<double>("grasp.approach_deg"), "°");
        approach_pitch_box_->setObjectName("approach_pitch");
        pregrasp_min_box_ = create_spin_box(0.0, config_.get<double>("motion.pregrasp_max_m"), config_.get<double>("grasp.pregrasp_min_m"), " m");
        pregrasp_max_box_ = create_spin_box(0.0, config_.get<double>("motion.pregrasp_max_m"), config_.get<double>("grasp.pregrasp_max_m"), " m");
        pregrasp_min_box_->setObjectName("pregrasp_min");
        pregrasp_max_box_->setObjectName("pregrasp_max");
        fixed_pregrasp_box_ = new QCheckBox("固定");
        fixed_pregrasp_box_->setChecked(config_.get<bool>("grasp.fixed_pregrasp"));
        fixed_pregrasp_box_->setToolTip("固定使用最小距离；关闭后在最小到最大距离内自动搜索。");
        approach_tolerance_box_ = create_spin_box(0.0, config_.get<double>("gui.tolerance_limit_deg"),
            config_.get<double>("grasp.tolerance_deg"), "°");
        approach_tolerance_box_->setObjectName("approach_tolerance");
        displacement_weight_box_ = create_spin_box(0.0, config_.get<double>("gui.weight_max"),
            kinematics_.get<double>("arm.minimal_displacement_weight"), "");
        displacement_weight_box_->setObjectName("displacement_weight");
        displacement_weight_box_->setSingleStep(config_.get<double>("gui.weight_step"));
        displacement_weight_box_->setToolTip("使用按关节速度缩放的关节变化平方和比较逆解。0 表示关闭这项偏好。");
        auto * angle_row = new QHBoxLayout();
        angle_row->addWidget(approach_pitch_box_);
        angle_row->addWidget(new QLabel("±"));
        angle_row->addWidget(approach_tolerance_box_);
        form->addRow("接近角", angle_row);
        form->addRow("变化权重", displacement_weight_box_);
        auto * distance_row = new QHBoxLayout();
        distance_row->addWidget(pregrasp_min_box_);
        distance_row->addWidget(new QLabel("～"));
        distance_row->addWidget(pregrasp_max_box_);
        distance_row->addWidget(fixed_pregrasp_box_);
        form->addRow("预抓取", distance_row);
        layout->addLayout(form);
        auto * actions = new QHBoxLayout();
        auto * reset = new QPushButton("复位目标");
        reset->setObjectName("reset_energy");
        reset->setToolTip("关闭直控，将物体恢复到此页的初始位置和姿态；不会移动机械臂。");
        grasp_plan_button_ = new QPushButton("规划抓取");
        grasp_plan_button_->setObjectName("plan_grasp");
        actions->addWidget(reset);
        actions->addWidget(grasp_plan_button_);
        layout->addLayout(actions);
        auto * note = new QLabel("规划包含预抓取和完整直线接近；使用下方“执行”。仅末端允许接触目标物体。");
        note->setWordWrap(true);
        layout->addWidget(note);
        grasp_result_label_ = new QLabel("已选接近角：--，变化评分：--");
        grasp_result_label_->setObjectName("grasp_result");
        layout->addWidget(grasp_result_label_);
        layout->addStretch();
        QObject::connect(reset, &QPushButton::clicked, [this]() {
            live_grasp_check_box_->setChecked(false);
            for (std::size_t index = 0; index < energy_fields_.size(); ++index) {
                const QSignalBlocker blocker(energy_fields_[index]);
                energy_fields_[index]->setValue(initial_energy_pose_[index]);
            }
            sync_energy_target();
            operation_label_->setText("抓取目标已复位，未移动机械臂。");
        });
        QObject::connect(energy_enabled_box_, &QCheckBox::toggled, [this](bool enabled) {
            if (!enabled) {
                live_grasp_check_box_->setChecked(false);
                if (ros_node_) { ros_node_->hide_energy_target(); }
            } else { sync_energy_target(); }
            set_motion_controls_enabled(motion_controls_enabled_);
        });
        QObject::connect(fixed_pregrasp_box_, &QCheckBox::toggled, [this](bool) {
            set_motion_controls_enabled(motion_controls_enabled_);
        });
        for (auto * field : {approach_pitch_box_, approach_tolerance_box_, displacement_weight_box_}) {
            QObject::connect(field, QOverload<double>::of(&QDoubleSpinBox::valueChanged), [this](double) {
                ++live_ik_generation_;
                if (live_grasp_check_box_->isChecked() && !live_grasp_timer_.isActive()) { live_grasp_timer_.start(); }
            });
        }
        QObject::connect(grasp_plan_button_, &QPushButton::clicked, [this]() { send_grasp_goal(); });
        live_grasp_timer_.setTimerType(Qt::PreciseTimer);
        live_grasp_timer_.setSingleShot(true);
        live_grasp_timer_.setInterval(config_.get<int>("gui.live_update_ms"));
        QObject::connect(&live_grasp_timer_, &QTimer::timeout, [this]() {
            if (!live_grasp_check_box_->isChecked() || !direct_mode_active_ || direct_source_ != "grasp") { return; }
            if (!motion_controls_enabled_) { live_grasp_timer_.start(); return; }
            send_grasp_goal(true);
        });
        QObject::connect(live_grasp_check_box_, &QCheckBox::toggled, [this](bool enabled) {
            ++live_ik_generation_;
            live_grasp_timer_.stop();
            grasp_reference_.reset();
            if (enabled) {
                live_ik_check_box_->setChecked(false);
                energy_enabled_box_->setChecked(true);
                if (!ros_node_ || !control_ready_ || !direct_mode_active_) {
                    const QSignalBlocker blocker(live_grasp_check_box_);
                    live_grasp_check_box_->setChecked(false);
                } else {
                    ros_node_->select_direct_source("grasp", [this](bool selected) {
                        if (!selected) { live_grasp_check_box_->setChecked(false); }
                        operation_label_->setText(selected ?
                            "抓取直控已开启，拖动物体开始控制。" : "抓取直控开启失败。");
                    });
                }
            } else if (ros_node_ && direct_source_ == "grasp") {
                ros_node_->select_direct_source("joint", [](bool) {});
                operation_label_->setText("抓取直控已关闭。");
            }
            set_motion_controls_enabled(motion_controls_enabled_);
        });
        return tab;
    }

    /** Object edits update one marker/scene snapshot and schedule only the latest live IK. */
    void sync_energy_target()
    {
        if (!ros_node_ || !robot_model_loaded_ || !energy_enabled_box_->isChecked()) { return; }
        geometry_msgs::msg::PoseStamped target;
        target.header.frame_id = robot_model_.base_link;
        target.pose.position.x = energy_fields_[0]->value();
        target.pose.position.y = energy_fields_[1]->value();
        target.pose.position.z = energy_fields_[2]->value();
        tf2::Quaternion q;
        q.setRPY(energy_fields_[3]->value(), energy_fields_[4]->value(), energy_fields_[5]->value());
        target.pose.orientation.x = q.x();
        target.pose.orientation.y = q.y();
        target.pose.orientation.z = q.z();
        target.pose.orientation.w = q.w();
        ros_node_->set_pose_target(target, false, true);
        if (live_grasp_check_box_->isChecked() && !live_grasp_timer_.isActive()) {
            live_grasp_timer_.start();
        }
    }

    /** Assemble object geometry and distance policy; lock the first successful live candidate. */
    void send_grasp_goal(bool live = false)
    {
        if (!robot_model_loaded_ || !energy_enabled_box_->isChecked()) { return; }
        if (pregrasp_max_box_->value() < pregrasp_min_box_->value() && !fixed_pregrasp_box_->isChecked()) {
            operation_label_->setText("最大预抓取距离不能小于最小距离。");
            return;
        }
        MoveArm::Goal goal;
        goal.goal_type = live ? MoveArm::Goal::GOAL_GRASP_IK : MoveArm::Goal::GOAL_PLAN_GRASP;
        goal.target_pose.header.frame_id = robot_model_.base_link;
        goal.end_effector_link = robot_model_.tip_link;
        goal.target_pose.pose.position.x = energy_fields_[0]->value();
        goal.target_pose.pose.position.y = energy_fields_[1]->value();
        goal.target_pose.pose.position.z = energy_fields_[2]->value();
        tf2::Quaternion q;
        q.setRPY(energy_fields_[3]->value(), energy_fields_[4]->value(), energy_fields_[5]->value());
        goal.target_pose.pose.orientation.x = q.x();
        goal.target_pose.pose.orientation.y = q.y();
        goal.target_pose.pose.orientation.z = q.z();
        goal.target_pose.pose.orientation.w = q.w();
        goal.approach_pitch_rad = approach_pitch_box_->value() * std::acos(-1.0) / 180.0;
        goal.override_grasp_preferences = true;
        goal.approach_tolerance_rad = approach_tolerance_box_->value() * std::acos(-1.0) / 180.0;
        goal.minimal_displacement_weight = displacement_weight_box_->value();
        goal.pregrasp_min_m = pregrasp_min_box_->value();
        goal.pregrasp_max_m = fixed_pregrasp_box_->isChecked() ? goal.pregrasp_min_m : pregrasp_max_box_->value();
        goal.fixed_pregrasp = fixed_pregrasp_box_->isChecked();
        goal.ik_timeout_s = live ? config_.get<double>("gui.live_ik_timeout_s") : 0.0;
        if (live && grasp_reference_) {
            goal.lock_grasp_reference = true;
            goal.grasp_axis_sign = grasp_reference_->grasp_axis_sign;
            goal.grasp_shoulder = grasp_reference_->grasp_shoulder;
            goal.grasp_plane_normal = grasp_reference_->grasp_plane_normal;
        }
        submit_goal(goal, live ? "正在更新抓取 IK……" : "正在规划预抓取和直线接近……", live);
    }

    /** Rename the saved definition without changing any robot target or stored trajectory. */
    void rename_named_state()
    {
        const auto old = named_state_list_->currentText();
        if (!saved_states_.count(old)) { return; }
        bool accepted = false;
        const auto name = QInputDialog::getText(this, "改名", "新名称",
            QLineEdit::Normal, old, &accepted).trimmed();
        if (!accepted || name == old) { return; }
        if (name.isEmpty() || name == "initial" || saved_states_.count(name)) {
            operation_label_->setText("改名失败：名称为空、保留或已存在。");
            return;
        }
        auto states = saved_states_;
        states.emplace(name, states.at(old));
        states.erase(old);
        if (!PoseStore::save(states)) { operation_label_->setText("改名失败：无法保存配置。"); return; }
        saved_states_ = std::move(states);
        named_state_list_->setItemText(named_state_list_->findText(old), name);
        named_state_list_->setCurrentText(name);
        set_motion_controls_enabled(motion_controls_enabled_);
        operation_label_->setText("姿态已改名：" + name);
    }

    /** Import validates the entire file, then asks once before overwriting duplicate definitions. */
    void import_named_states()
    {
        const auto path = QFileDialog::getOpenFileName(this, "导入姿态", {}, "JSON (*.json)");
        if (path.isEmpty()) { return; }
        try {
            const auto imported = PoseStore::import_file(path, robot_model_);
            auto states = saved_states_;
            QStringList duplicates;
            for (const auto & [name, joints] : imported) {
                if (states.count(name)) { duplicates.append(name); }
            }
            if (!duplicates.isEmpty() && QMessageBox::question(this, "导入姿态",
                "覆盖同名姿态：" + duplicates.join("、") + "？",
                QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes) { return; }
            for (const auto & [name, joints] : imported) { states[name] = joints; }
            if (!PoseStore::save(states)) { throw std::runtime_error("无法保存导入的姿态。"); }
            saved_states_ = std::move(states);
            const auto selected = named_state_list_->currentText();
            named_state_list_->clear();
            named_state_list_->addItem("initial");
            for (const auto & [name, joints] : saved_states_) { named_state_list_->addItem(name); }
            named_state_list_->setCurrentText(selected);
            operation_label_->setText(QString("已导入 %1 个姿态，未发送运动命令。").arg(imported.size()));
        } catch (const std::exception & error) {
            operation_label_->setText("导入失败：" + QString::fromUtf8(error.what()));
        }
    }

    QDoubleSpinBox * create_spin_box(
        double minimum,
        double maximum,
        double initial_value,
        const QString & suffix)
    {
        auto * spin_box = new QDoubleSpinBox();
        spin_box->setRange(minimum, maximum);
        spin_box->setDecimals(config_.get<int>("gui.spin_decimals"));
        spin_box->setSingleStep(config_.get<double>("gui.spin_step"));
        spin_box->setValue(initial_value);
        spin_box->setSuffix(suffix);
        return spin_box;
    }

    /** Keep showing the actual mode while waiting for the requested switch. */
    void request_direct_mode(bool enable)
    {
        // Stop scheduling and invalidate results before asking the controller to switch.
        live_ik_check_box_->setChecked(false);
        live_grasp_check_box_->setChecked(false);
        mode_buttons_->button(direct_mode_active_ ? 1 : 0)->setChecked(true);
        requested_direct_mode_ = enable;
        direct_mode_switch_timer_.start();
        set_motion_controls_enabled(motion_controls_enabled_);
        direct_mode_status_label_->setText("正在切换控制模式……");

        if (!ros_node_) {
            report_direct_mode_failure("GUI 尚未连接 ROS 节点。");
            return;
        }
        ros_node_->request_direct_mode(enable, [this](const std::string & error) {
            report_direct_mode_failure(error);
        });
    }

    /** Release the switch after rejection, service failure, or missing status. */
    void report_direct_mode_failure(const std::string & error)
    {
        direct_mode_switch_timer_.stop();
        set_motion_controls_enabled(motion_controls_enabled_);
        direct_mode_status_label_->setText(
            "模式切换失败：" + QString::fromStdString(error));
    }

    void copy_current_state_to_joint_targets()
    {
        if (!robot_model_loaded_) {
            operation_label_->setText("无法复制：尚未载入 /robot_description。");
            return;
        }

        for (std::size_t index = 0; index < robot_model_.joint_names.size(); ++index) {
            const auto position =
                latest_joint_positions_.find(robot_model_.joint_names[index]);

            if (position == latest_joint_positions_.end()) {
                operation_label_->setText(
                    "无法复制：尚未收到完整的关节状态。");
                return;
            }

            joint_target_boxes_[index]->setValue(position->second);
        }

        operation_label_->setText("已将当前 mock 状态复制到关节目标。未发送运动命令。");
    }

    /** Copy a complete TF target and report whether arming can use that snapshot. */
    bool copy_current_tool_pose_to_target()
    {
        if (!ros_node_ || !robot_model_loaded_) {
            operation_label_->setText("无法复制：尚未连接 ROS 或载入机器人模型。");
            return false;
        }

        try {
            const auto pose =
                ros_node_->read_tool_pose(robot_model_.base_link, robot_model_.tip_link);
            end_effector_link_edit_->setText(QString::fromStdString(robot_model_.tip_link));
            update_pose_target_inputs(robot_model_.base_link, pose);
            operation_label_->setText("已将当前末端位姿复制到目标。");
            return true;
        } catch (const tf2::TransformException &) {
            operation_label_->setText("无法复制：尚未收到末端 TF。");
        }
        return false;
    }

    /** Delete only the confirmed saved definition; current targets and stored plans remain valid. */
    void delete_selected_named_state()
    {
        const auto name = named_state_list_->currentText();
        if (!saved_states_.count(name) ||
            QMessageBox::question(
                this, "删除姿态", QString("删除“%1”？").arg(name),
                QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes)
        {
            return;
        }
        auto updated_states = saved_states_;
        updated_states.erase(name);
        if (!PoseStore::save(updated_states)) {
            operation_label_->setText("删除失败：无法写入本机姿态配置。");
            return;
        }
        saved_states_.swap(updated_states);
        named_state_list_->removeItem(named_state_list_->findText(name));
        named_state_list_->setCurrentIndex(0);
        operation_label_->setText("姿态已删除：" + name);
    }

    /** Persist a complete current-feedback snapshot; saving never issues a motion request. */
    void save_current_named_state(bool overwrite = false)
    {
        const auto name = overwrite ? named_state_list_->currentText() : named_state_edit_->text().trimmed();
        if (name.isEmpty() || name == "initial" || (!overwrite && saved_states_.count(name))) {
            operation_label_->setText("保存失败：请输入未使用的新名称，initial 为内置姿态。");
            return;
        }
        if (overwrite && QMessageBox::question(this, "更新姿态",
            QString("用当前关节状态覆盖“%1”？").arg(name),
            QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes) { return; }
        if (!control_ready_ || std::chrono::steady_clock::now() - joint_state_time_ > std::chrono::milliseconds(config_.get<int>("common.feedback_timeout_ms"))) {
            operation_label_->setText("保存失败：关节反馈已过期。");
            return;
        }
        QVariantMap joints;
        for (std::size_t index = 0; index < robot_model_.joint_names.size(); ++index) {
            const auto & joint_name = robot_model_.joint_names[index];
            const auto current = latest_joint_positions_.find(joint_name);
            const auto & [lower, upper] = robot_model_.joint_limits[index];
            if (current == latest_joint_positions_.end() || !std::isfinite(current->second) ||
                current->second < lower || current->second > upper)
            {
                operation_label_->setText("保存失败：尚未收到完整有效的关节状态。");
                return;
            }
            joints.insert(QString::fromStdString(joint_name), current->second);
        }
        if (joints.isEmpty()) {
            operation_label_->setText("保存失败：尚未载入机器人模型。");
            return;
        }
        auto updated_states = saved_states_;
        updated_states[name] = joints;
        if (!PoseStore::save(updated_states)) {
            operation_label_->setText("保存失败：无法写入本机姿态配置。");
            return;
        }
        saved_states_ = std::move(updated_states);
        if (named_state_list_->findText(name) < 0) { named_state_list_->addItem(name); }
        named_state_list_->setCurrentText(name);
        named_state_edit_->clear();
        operation_label_->setText("姿态已保存：" + name);
    }

    /** Built-in names use SRDF; user poses plan named joint values with current model limits. */
    void send_named_state_goal()
    {
        const auto name = named_state_list_->currentText();
        MoveArm::Goal goal;
        if (name == "initial") {
            goal.goal_type = MoveArm::Goal::GOAL_NAMED_STATE;
            goal.named_state = "initial";
        } else {
            const auto saved = saved_states_.find(name);
            if (saved == saved_states_.end()) {
                operation_label_->setText("规划失败：所选姿态不存在。");
                return;
            }
            MoveArm::Result target;
            for (auto joint = saved->second.cbegin(); joint != saved->second.cend(); ++joint) {
                bool numeric = false;
                const double value = joint.value().toDouble(&numeric);
                if (!numeric) {
                    operation_label_->setText("规划失败：保存的姿态包含无效关节值。");
                    return;
                }
                target.joint_names.push_back(joint.key().toStdString());
                target.joint_targets_rad.push_back(value);
            }
            try {
                // Whole-set validation also prevents applying poses saved for a different robot.
                update_ik_joint_targets(target);
            } catch (const std::exception & error) {
                operation_label_->setText("规划失败：" + QString::fromStdString(error.what()));
                return;
            }
            goal.goal_type = MoveArm::Goal::GOAL_JOINT_POSITIONS;
            goal.joint_names = target.joint_names;
            goal.joint_targets_rad = target.joint_targets_rad;
        }
        submit_goal(goal, "正在规划姿态：" + name);
    }

    /** Send all inputs, or edit one slider axis while preserving other feedback. */
    void send_joint_targets_goal(int dragged_joint = -1)
    {
        const bool was_live = live_ik_check_box_->isChecked() || live_grasp_check_box_->isChecked();
        if (!control_ready_ || (!motion_controls_enabled_ && !was_live)) { return; }
        if (direct_mode_active_) {
            live_ik_check_box_->setChecked(false);
            live_grasp_check_box_->setChecked(false);
            ++live_ik_generation_;
        }
        if (!robot_model_loaded_) {
            operation_label_->setText("失败：尚未载入 /robot_description。");
            return;
        }

        MoveArm::Goal goal;
        goal.goal_type = MoveArm::Goal::GOAL_JOINT_POSITIONS;
        goal.joint_names = robot_model_.joint_names;

        for (std::size_t index = 0; index < joint_target_boxes_.size(); ++index) {
            double position = joint_target_boxes_[index]->value();
            // A single-axis drag preserves every other joint's latest feedback.
            if (dragged_joint >= 0 && static_cast<int>(index) != dragged_joint) {
                const auto current = latest_joint_positions_.find(goal.joint_names[index]);
                if (current == latest_joint_positions_.end()) {
                    operation_label_->setText("失败：尚未收到完整的关节状态。");
                    return;
                }
                position = current->second;
            }
            else {
                // Display decimals may round a CAD bound such as pi outward; preserve exact model bounds.
                // Other axes copied from feedback above are never normalized into a different command.
                position = std::clamp(position, robot_model_.joint_limits[index].first,
                    robot_model_.joint_limits[index].second);
            }
            goal.joint_targets_rad.push_back(position);
        }

        // Never send a target into a controller switch still awaiting confirmation.
        if (direct_mode_switch_timer_.isActive()) {
            operation_label_->setText("请等待控制模式切换完成。");
            return;
        }
        if (direct_mode_active_) {
            if (!ros_node_) {
                operation_label_->setText("失败：GUI 尚未连接 ROS 节点。");
                return;
            }
            ros_node_->send_direct_joint_targets(goal.joint_names, goal.joint_targets_rad);
            operation_label_->setText("已发送直接关节目标。");
            return;
        }

        submit_goal(goal, "正在请求关节目标规划……");
    }

    /** Assemble the same Pose snapshot for the RViz marker and the planning request. */
    geometry_msgs::msg::PoseStamped read_pose_target_inputs() const
    {
        geometry_msgs::msg::PoseStamped target;
        target.header.frame_id = target_frame_edit_->text().trimmed().toStdString();
        target.pose.position.x = target_x_box_->value();
        target.pose.position.y = target_y_box_->value();
        target.pose.position.z = target_z_box_->value();
        tf2::Quaternion rotation;
        rotation.setRPY(
            target_roll_box_->value(), target_pitch_box_->value(), target_yaw_box_->value());
        target.pose.orientation.x = rotation.x();
        target.pose.orientation.y = rotation.y();
        target.pose.orientation.z = rotation.z();
        target.pose.orientation.w = rotation.w();
        return target;
    }

    /** Publish an edited target only after its model and frame are available. */
    void sync_pose_target_marker()
    {
        if (!ros_node_ || !robot_model_loaded_) {
            return;
        }
        const auto target = read_pose_target_inputs();
        if (target.header.frame_id.empty()) {
            return;
        }
        pose_target_initialized_ = true;
        ros_node_->set_pose_target(target, position_only_check_box_->isChecked());
        if (live_ik_check_box_->isChecked() && direct_mode_active_ &&
            !live_ik_timer_.isActive())
        {
            live_ik_timer_.start();
        }
    }

    /** Submit one pose snapshot for IK preview or trajectory planning. */
    void send_pose_goal(bool compute_ik = false, bool live_control = false)
    {
        if (!robot_model_loaded_) {
            operation_label_->setText("失败：尚未载入 /robot_description。");
            return;
        }

        const std::string target_frame =
            target_frame_edit_->text().trimmed().toStdString();
        const std::string end_effector_link =
            end_effector_link_edit_->text().trimmed().toStdString();

        if (target_frame.empty() || end_effector_link.empty()) {
            operation_label_->setText("失败：目标坐标系和末端 link 不能为空。");
            return;
        }

        MoveArm::Goal goal;
        goal.goal_type = compute_ik ? MoveArm::Goal::GOAL_COMPUTE_IK : MoveArm::Goal::GOAL_POSE;
        goal.target_pose = read_pose_target_inputs();
        goal.position_only = position_only_check_box_->isChecked();
        // Manual preview keeps the configured timeout; tracking uses a shorter solve budget.
        goal.ik_timeout_s = live_control ? config_.get<double>("gui.live_ik_timeout_s") : 0.0;
        goal.end_effector_link = end_effector_link;
        goal.goal_position_tolerance_m = position_tolerance_box_->value();
        goal.goal_orientation_tolerance_rad = orientation_tolerance_box_->value();

        submit_goal(goal, compute_ik ? "正在计算 IK……" :
            (goal.position_only ? "正在请求末端位置规划……" : "正在请求末端 Pose 规划……"),
            live_control);
    }

    /** Deliver Action results; IK fills inputs while planning/execution manages stored plans. */
    void submit_goal(
        MoveArm::Goal goal,
        const QString & start_message,
        bool live_control = false)
    {
        if (!ros_node_) {
            operation_label_->setText("失败：GUI 尚未连接 ROS 节点。");
            return;
        }

        goal.velocity_scale = velocity_box_->value();
        goal.acceleration_scale = acceleration_box_->value();
        const auto live_generation = live_ik_generation_;
        executing_ = goal.goal_type == MoveArm::Goal::GOAL_EXECUTE_PLAN;
        stop_requested_ = false;
        set_motion_controls_enabled(false);
        operation_label_->setText(start_message);

        ros_node_->send_goal(
            goal,
            [this, goal_type = goal.goal_type, live_control, live_generation](const std::string & status) {
                if (live_control && live_generation != live_ik_generation_) {
                    return;
                }
                if (!stop_requested_) {
                    operation_label_->setText(QString::fromStdString(status));
                    stop_button_->setEnabled(
                        goal_type == MoveArm::Goal::GOAL_EXECUTE_PLAN ||
                        live_ik_check_box_->isChecked());
                }
            },
            [this, goal_type = goal.goal_type, contact_tip = goal.end_effector_link,
                live_control, live_generation](
                rclcpp_action::ResultCode code,
                const MoveArm::Result & result) {
                // Closing the switch or changing control semantics discards even a successful result.
                if (live_control && ((!live_ik_check_box_->isChecked() && !live_grasp_check_box_->isChecked()) ||
                    !control_ready_ || !direct_mode_active_ || direct_mode_switch_timer_.isActive() ||
                    live_generation != live_ik_generation_))
                {
                    set_motion_controls_enabled(true);
                    return;
                }
                executing_ = false;
                const bool grasp_ik = goal_type == MoveArm::Goal::GOAL_GRASP_IK;
                const bool compute_ik = goal_type == MoveArm::Goal::GOAL_COMPUTE_IK || grasp_ik;
                const bool apply_end = goal_type == MoveArm::Goal::GOAL_APPLY_PLAN_END;
                bool success = code == rclcpp_action::ResultCode::SUCCEEDED;
                QString message = QString::fromStdString(result.message);
                if (success && (compute_ik || apply_end)) {
                    try {
                        update_ik_joint_targets(result);
                        if (apply_end) {
                            message = "规划终点已应用。";
                        } else if (live_control) {
                            if (grasp_ik) { grasp_reference_ = result; }
                            const std::string source = grasp_ik ? "grasp" : "tool";
                            if (direct_source_ == source) {
                                ros_node_->send_direct_joint_targets(
                                    result.joint_names, result.joint_targets_rad, source,
                                    grasp_ik ? contact_tip : std::string{});
                                message = grasp_ik ? "抓取直控：目标已发送。" : "末端直控：目标已发送。";
                            }
                        } else {
                            message = "IK 求解成功，已填入关节目标。";
                        }
                    } catch (const std::exception & error) {
                        success = false;
                        message = QString::fromStdString(error.what());
                    }
                }
                if (success && goal_type == MoveArm::Goal::GOAL_CLEAR_PLAN) { message = "规划已取消。"; }
                if (success && (grasp_ik || goal_type == MoveArm::Goal::GOAL_PLAN_GRASP)) {
                    grasp_result_label_->setText(QString("已选接近角：%1°，变化评分：%2")
                        .arg(result.chosen_approach_pitch_rad * 180.0 / std::acos(-1.0), 0, 'f',
                            config_.get<int>("gui.spin_decimals"))
                        .arg(result.displacement_cost, 0, 'g', config_.get<int>("gui.spin_decimals")));
                }
                if (success && goal_type == MoveArm::Goal::GOAL_PLAN_GRASP) {
                    message = QString("抓取规划完成：方向 %1，预抓取 %2 m，直线段 100%。")
                        .arg(result.grasp_axis_sign).arg(result.pregrasp_distance_m, 0, 'f', 3);
                }
                const QString prefix = code == rclcpp_action::ResultCode::CANCELED ?
                    "已停止：" : (success ? "成功：" : "失败：");
                operation_label_->setText(
                    compute_ik || apply_end || goal_type == MoveArm::Goal::GOAL_CLEAR_PLAN ?
                        prefix + message :
                    QString("%1%2\n轨迹点数：%3")
                        .arg(prefix).arg(message).arg(result.trajectory_point_count));
                set_motion_controls_enabled(true);
            });
    }

    /** Keep execution, target requests and mode switching consistent with the active request. */
    void set_motion_controls_enabled(bool enabled)
    {
        motion_controls_enabled_ = enabled;
        const bool live = live_ik_check_box_->isChecked() || live_grasp_check_box_->isChecked();
        stop_button_->setEnabled(live || (direct_mode_active_ && control_ready_) || (executing_ && !enabled && !stop_requested_));
        const bool ready = control_ready_ && action_available_ && robot_model_loaded_ && tf_available_;
        const bool idle = enabled && ready && !direct_mode_switch_timer_.isActive();
        const bool can_plan = idle && !direct_mode_active_;
        execute_plan_button_->setEnabled(can_plan && planned_trajectory_available_);
        execution_method_->setEnabled(can_plan);
        save_state_button_->setEnabled(idle && robot_model_loaded_);
        named_state_list_->setEnabled(idle);
        delete_state_button_->setEnabled(
            idle && saved_states_.count(named_state_list_->currentText()));
        named_state_edit_->setEnabled(idle);
        // Clearing stays available after a mode switch hides a previously stored plan.
        clear_plan_button_->setEnabled(idle);
        named_state_button_->setEnabled(can_plan);
        joint_targets_button_->setEnabled(idle);
        pose_button_->setEnabled(can_plan);
        velocity_box_->setEnabled(idle);
        acceleration_box_->setEnabled(idle);
        collision_check_box_->setEnabled(idle);
        rename_state_button_->setEnabled(idle && saved_states_.count(named_state_list_->currentText()));
        update_state_button_->setEnabled(idle && saved_states_.count(named_state_list_->currentText()));
        import_state_button_->setEnabled(idle);
        export_state_button_->setEnabled(enabled && !saved_states_.empty());
        grasp_plan_button_->setEnabled(can_plan && energy_enabled_box_->isChecked());
        energy_enabled_box_->setEnabled(idle || live);
        for (auto * field : energy_fields_) { field->setEnabled(idle || live_grasp_check_box_->isChecked()); }
        for (auto * field : {approach_pitch_box_, approach_tolerance_box_, displacement_weight_box_, pregrasp_min_box_, pregrasp_max_box_}) {
            field->setEnabled(idle || live_grasp_check_box_->isChecked());
        }
        pregrasp_max_box_->setEnabled((idle || live) && !fixed_pregrasp_box_->isChecked());
        fixed_pregrasp_box_->setEnabled(idle);
        live_grasp_check_box_->setEnabled(ready && direct_mode_active_ &&
            !direct_mode_switch_timer_.isActive() && (enabled || live));
        for (auto * slider : joint_sliders_) { slider->setEnabled(ready && (enabled || live)); }
        for (auto * field : joint_target_boxes_) { field->setEnabled(ready && (enabled || live)); }
        ik_button_->setEnabled(idle && !live);
        reset_target_button_->setEnabled(
            initial_tool_pose_.has_value() && !direct_mode_switch_timer_.isActive() &&
            (enabled || live));
        live_ik_check_box_->setEnabled(
            control_ready_ && tf_available_ && direct_mode_active_ && robot_model_loaded_ &&
            (action_available_ || (ros_node_ && ros_node_->has_observation_channel())) &&
            !direct_mode_switch_timer_.isActive() && (enabled || live));
        if (ros_node_ && ros_node_->tool_only()) {
            live_ik_check_box_->setEnabled(false);
            position_only_check_box_->setEnabled(false);
            end_effector_link_edit_->setReadOnly(true);
            collision_check_box_->setEnabled(false);
        }
        // Direct IK stays interruptible while its Action result is pending.
        for (auto * button : mode_buttons_->buttons()) {
            button->setEnabled(!(ros_node_ && ros_node_->tool_only()) && ready &&
                !direct_mode_switch_timer_.isActive() && (enabled || live));
        }
    }
};

}
