#include "../src/arm_control_window.hpp"
#include <QTemporaryDir>
#include <QDialog>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <thread>
#include <iostream>
using namespace arm_v2_cat;

/** Actual Qt callbacks against the running MoveIt/mock chain, with isolated user settings. */
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    QApplication application(argc, argv);
    QTemporaryDir config;
    QSettings::setPath(QSettings::NativeFormat, QSettings::UserScope, config.path());
    ArmControlWindow window;
    double yaw_upper = 0.0;
    std::string last_direct_status;
    auto ros = std::make_shared<GuiRosNode>(
        [&window](JointState::SharedPtr msg) { window.update_joint_state(msg); },
        [&window, &yaw_upper](const RobotModelInfo & model) { window.update_robot_model(model); yaw_upper = model.joint_limits.front().second; },
        [&window](bool direct) { window.update_direct_mode(direct); },
        [&window](const std::string & frame, const std::array<double,6> & pose) {
            window.update_pose_target_inputs(frame, pose);
        },
        [&window](const std::string & frame, const std::array<double,6> & pose) {
            window.update_energy_target_inputs(frame, pose);
        },
        [&window](bool ready) { window.update_control_ready(ready); },
        [&window](bool plan) { window.update_plan_available(plan); },
        [&window](bool enabled) { window.update_collision_check(enabled); },
        [&window](const std::string & source) { window.update_direct_source(source); },
        [&window, &last_direct_status](const std::string & status) {
            last_direct_status = status; window.update_direct_status(status); });
    window.attach_ros_node(ros);
    std::string arm_prefix;
    ros->get_parameter_or("arm_prefix", arm_prefix, std::string{});
    auto probe = std::make_shared<rclcpp::Node>("gui_regression_probe");
    std::map<std::string,double> actual;
    std::size_t commands = 0;
    std::vector<double> last_target;
    auto states = probe->create_subscription<JointState>("joint_states", rclcpp::SensorDataQoS(),
        [&actual](JointState::ConstSharedPtr msg) {
            for (std::size_t i=0; i<msg->name.size() && i<msg->position.size(); ++i) {
                actual[msg->name[i]] = msg->position[i];
            }
        });
    auto targets = probe->create_subscription<arm_v2_cat_interfaces::msg::DirectTarget>(
        "direct_joint_targets", 100,
        [&commands, &last_target](arm_v2_cat_interfaces::msg::DirectTarget::ConstSharedPtr msg) { ++commands; last_target = msg->joints.position; });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(ros);
    executor.add_node(probe);
    window.show();
    auto pump = [&]() {
        executor.spin_some();
        application.processEvents();
        window.update_tool_pose();
        window.update_action_server_status(ros->is_move_arm_server_available());
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    };
    auto require = [](bool condition, const std::string & message) {
        if (!condition) { throw std::runtime_error(message); }
    };
    auto wait = [&](std::function<bool()> predicate, const std::string & message, double seconds=15) {
        const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
        while (std::chrono::steady_clock::now() < until) {
            pump();
            if (predicate()) { return; }
        }
        const auto status = window.findChild<QLabel *>("operation");
        throw std::runtime_error(message + ": " + (status ? status->text().toStdString() : ""));
    };
    auto button = [&](const QString & text) {
        if (text == "规划关节目标" || text == "发送直接关节目标") {
            return window.findChild<QPushButton *>("joint_action");
        }
        for (auto * item : window.findChildren<QPushButton *>()) {
            if (item->text() == text) { return item; }
        }
        throw std::runtime_error("Missing button: " + text.toStdString());
    };
    auto modal_yes = []() {
        QTimer::singleShot(80, []() {
            auto * box = qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
            if (box && box->button(QMessageBox::Yes)) { box->button(QMessageBox::Yes)->click(); }
        });
    };
    int result = 0;
    try {
        wait([&]() { return button("直接")->isEnabled(); }, "GUI never became ready", 30);
        if (!arm_prefix.empty()) {
            button("轨迹")->click();
            wait([&]() { return button("规划关节目标")->isEnabled(); }, "Dual-arm GUI did not take trajectory ownership");
        }
        auto * poses = window.findChild<QComboBox *>("saved_poses");
        auto * name = window.findChild<QLineEdit *>("pose_name");
        auto * method = window.findChild<QComboBox *>("execution_method");
        auto * slider = window.findChild<QSlider *>("slider_0");
        auto * joint = window.findChild<QDoubleSpinBox *>("joint_0");
        auto * live = window.findChild<QCheckBox *>("live_tool");
        require(poses && name && slider && joint && method && live, "Dynamic widgets missing");
        const Settings runtime("runtime.yaml"), ik_config("kinematics.yaml");
        auto * tolerance = window.findChild<QDoubleSpinBox *>("approach_tolerance");
        auto * weight = window.findChild<QDoubleSpinBox *>("displacement_weight");
        require(tolerance && weight &&
            tolerance->value() == runtime.get<double>("grasp.tolerance_deg") &&
            weight->value() == ik_config.get<double>("arm.minimal_displacement_weight"),
            "Grasp UI did not load configured defaults");
        std::cout << "PASS: configured grasp tolerance and PickIK weight defaults\\n";
        const auto before = commands;
        name->setText("snapshot");
        button("保存当前")->click();
        require(poses->currentText() == "snapshot", "Save current pose failed");
        QTimer::singleShot(80, []() {
            auto * dialog = qobject_cast<QInputDialog *>(QApplication::activeModalWidget());
            if (dialog) { dialog->setTextValue("renamed"); dialog->accept(); }
        });
        button("改名")->click();
        require(poses->currentText() == "renamed", "Rename failed");
        modal_yes();
        button("更新")->click();
        require(PoseStore::load().count("renamed") == 1 &&
            window.findChild<QLabel *>("operation")->text().contains("已保存"),
            "Update confirmation/persistence failed");
        const auto backup = config.filePath("backup.json");
        QTimer::singleShot(80, [backup]() {
            auto * dialog = qobject_cast<QFileDialog *>(QApplication::activeModalWidget());
            if (dialog) {
                // Enter an absolute filename as a user would, avoiding async directory-model selection.
                auto * field = dialog->findChild<QLineEdit *>("fileNameEdit");
                if (field) { field->setText(backup); }
                QMetaObject::invokeMethod(dialog, "accept");
            }
        });
        require(button("导出")->isEnabled(), "Export button disabled");
        button("导出")->click();
        require(QFile::exists(backup), "Export failed: " +
            window.findChild<QLabel *>("operation")->text().toStdString());
        modal_yes();
        button("删除")->click();
        require(poses->findText("renamed") < 0, "Delete failed");
        QTimer::singleShot(80, [backup]() {
            auto * dialog = qobject_cast<QFileDialog *>(QApplication::activeModalWidget());
            if (dialog) {
                // Enter an absolute filename as a user would, avoiding async directory-model selection.
                auto * field = dialog->findChild<QLineEdit *>("fileNameEdit");
                if (field) { field->setText(backup); }
                QMetaObject::invokeMethod(dialog, "accept");
            }
        });
        button("导入")->click();
        require(poses->findText("renamed") >= 0, "Import failed");
        poses->setCurrentText("initial");
        require(!button("删除")->isEnabled() && !button("改名")->isEnabled() &&
            !button("更新")->isEnabled(), "Built-in initial is editable");
        require(commands == before, "Pose management sent a movement command");
        std::cout << "PASS: Qt save/rename/update/export/delete/import and initial protection\n";

        // New CAD bounds and continuous numeric/slider input are checked without issuing motion.
        auto *pitch2=window.findChild<QDoubleSpinBox *>("joint_3");
        auto *continuous=window.findChild<QDoubleSpinBox *>("joint_6");
        auto *continuous_slider=window.findChild<QSlider *>("slider_6");
        require(pitch2 && continuous && continuous_slider,"New model joint controls missing");
        require(std::abs(pitch2->minimum()+5.*M_PI/180.)<5.1e-5,"Pitch2 GUI does not reflect -5 degree limit");
        pitch2->setValue(-1.);require(pitch2->value()>=-.08731,"Pitch2 input accepted below its bound");pitch2->setValue(0.);
        continuous->setValue(2.*M_PI+.125);
        const double unwrapped=continuous->value();
        require(unwrapped>2.*M_PI,"Continuous numeric input was clipped to a canonical turn");
        continuous_slider->setValue(continuous_slider->value()+100);
        require(continuous->value()>unwrapped,"Continuous slider lost its selected winding");
        continuous->setValue(0.);
        require(commands==before,"Editing trajectory targets issued direct motion");
        std::cout << "PASS: new pitch2 bound and continuous numeric/slider winding\n";

        // Move away from the URDF startup limit before checking live Cartesian edits.
        window.findChild<QDoubleSpinBox *>("joint_1")->setValue(.15);
        window.findChild<QDoubleSpinBox *>("joint_2")->setValue(.10);
        window.findChild<QDoubleSpinBox *>("joint_4")->setValue(.10);
        button("规划关节目标")->click();
        wait([&]() { return button("执行")->isEnabled(); }, "Interior posture plan failed");
        method->setCurrentIndex(1);
        button("执行")->click();
        wait([&]() { return button("规划关节目标")->isEnabled() && !button("执行")->isEnabled(); },
            "Interior posture application failed");
        button("直接")->click();
        wait([&]() { return button("发送直接关节目标")->isEnabled(); }, "Direct switch not confirmed");
        const double initial = joint->value();
        const auto joint_name = arm_prefix.empty() ? actual.begin()->first : arm_prefix + "link_002_joint";
        slider->setValue(qRound((initial + 0.08) * 10000));
        wait([&]() { return std::abs(actual.at(joint_name) - (initial + 0.08)) < 0.001; },
            "Slider did not move mock feedback");
        const auto before_limit = commands;
        joint->setValue(joint->maximum()); button("发送直接关节目标")->click();
        wait([&]() { return commands > before_limit && !last_target.empty() && last_target[0] > yaw_upper - .001; }, "Rounded limit target not published");
        require(!last_target.empty() && std::abs(last_target[0] - yaw_upper) < 1e-10,
            "Display rounding changed the exact CAD joint limit");
        joint->setValue(initial + .08); button("发送直接关节目标")->click();
        wait([&]() { return std::abs(actual.at(joint_name) - (initial + .08)) < .001; }, "Return from limit input");
        std::cout << "PASS: exact model limit preserved across rounded GUI input\n";
        live->setChecked(true);
        for (int i=0; i<40; ++i) { pump(); }
        require(live->isChecked(), "Live tool did not arm");
        auto * x = window.findChild<QDoubleSpinBox *>("pose_0");
#ifdef ARM_VR_STANDALONE_UI
        const auto tool_before = actual;
        x->setValue(x->value() + 0.003);
        wait([&]() {
            return std::any_of(actual.begin(), actual.end(), [&](const auto &entry) {
                return tool_before.count(entry.first) && std::abs(entry.second - tool_before.at(entry.first)) > 1e-5;
            });
        }, "Native live tool did not move the simulated arm");
        // Start the drag at the measured, settled calibration posture, clear of the startup limit.
        live->setChecked(false);
        for (int i = 0; i < 40; ++i) { pump(); }
        const std::array<double, 7> posture{.4787, .2589, -.7010, .8750, -.3146, -.4329, -.3556};
        for (int i = 0; i < 7; ++i) {
            window.findChild<QDoubleSpinBox *>(QString("joint_%1").arg(i))->setValue(posture[i]);
        }
        button("发送直接关节目标")->click();
        wait([&]() {
            for (int i = 0; i < 7; ++i) {
                const auto name = arm_prefix+"link_00"+std::to_string(i+2)+"_joint";
                if (std::abs(actual.at(name)-posture[i]) > .001) { return false; }
            }
            return true;
        }, "Could not settle at the drag starting posture");
        live->setChecked(true);
        for (int i = 0; i < 50; ++i) { pump(); }
        require(live->isChecked(), "Could not arm at drag posture");
        // Exercise the marker server while the mouse is held, before any release event.
        using MarkerFeedback = visualization_msgs::msg::InteractiveMarkerFeedback;
        auto mouse = probe->create_publisher<MarkerFeedback>("end_effector_target/feedback", 10);
        wait([&]() { return mouse->get_subscription_count() > 0; }, "Marker server unavailable");
        // Wait for the TF broadcaster to catch up with the instantaneous test repositioning.
        wait([&]() {
            const auto pose = ros->read_tool_pose(arm_prefix+"base_link", arm_prefix+"tool0");
            return std::abs(pose[0]-.0851)<.001 && std::abs(pose[1]+.2631)<.001 &&
                std::abs(pose[2]-.3950)<.001;
        }, "TF did not settle at the calibrated starting pose");
        const auto origin = ros->read_tool_pose(arm_prefix+"base_link", arm_prefix+"tool0");
        MarkerFeedback drag;
        drag.header.frame_id = arm_prefix+"base_link";
        drag.marker_name = "end_effector_target";
        drag.client_id = "held_drag_regression";
        drag.control_name = "move_x";
        drag.pose.position.y = origin[1];
        drag.pose.position.z = origin[2];
        tf2::Quaternion orientation;
        orientation.setRPY(origin[3], origin[4], origin[5]);
        drag.pose.orientation.x = orientation.x(); drag.pose.orientation.y = orientation.y();
        drag.pose.orientation.z = orientation.z(); drag.pose.orientation.w = orientation.w();
        drag.pose.position.x = origin[0];
        drag.event_type = MarkerFeedback::MOUSE_DOWN;
        mouse->publish(drag);
        drag.event_type = MarkerFeedback::POSE_UPDATE;
        // Two successive strokes must each move the TCP during the same press.
        for (int stroke = 0; stroke < 2; ++stroke) {
            const double start = ros->read_tool_pose(drag.header.frame_id, arm_prefix+"tool0")[0];
            for (int step = 1; step <= 160; ++step) {
                drag.header.stamp = probe->now();
                drag.pose.position.x = origin[0] + .008 * (stroke + step / 160.);
                mouse->publish(drag);
                pump();
                if (step % 40 == 0) {
                    std::cout << "drag sample " << step << " target=" << drag.pose.position.x
                        << " actual=" << ros->read_tool_pose(drag.header.frame_id, arm_prefix+"tool0")[0] << std::endl;
                }
            }
            const double displacement = ros->read_tool_pose(drag.header.frame_id, arm_prefix+"tool0")[0] - start;
            require(std::abs(x->value()-drag.pose.position.x) < .001, "Marker did not update target during press");
            std::cout << "held stroke " << stroke + 1 << " TCP delta " << displacement << " m" << std::endl;
            require(displacement > .0003, "TCP stalled during held marker updates");
        }
        drag.event_type = MarkerFeedback::MOUSE_UP;
        mouse->publish(drag);
        wait([&]() { return std::abs(ros->read_tool_pose(drag.header.frame_id, arm_prefix+"tool0")[0] -
            drag.pose.position.x) < .002; }, "TCP did not reach final released target");
#else
        const auto tool_before = commands;
        x->setValue(x->value() + 0.001);
        wait([&]() { return commands > tool_before; }, "Live tool did not issue a target");
#endif
        slider->setValue(slider->value() + 100);
        wait([&]() { return !live->isChecked(); }, "Joint drag did not revoke live IK");
        wait([&]() { return button("轨迹")->isEnabled(); }, "Pending IK did not finish");
        button("轨迹")->click();
        wait([&]() { return button("规划关节目标")->isEnabled(); }, "Trajectory switch not confirmed");
        std::cout << "PASS: actual slider feedback, live tool and manual takeover\n";

        // Remove actual feedback, then restore it: the UI must disarm and require explicit rearming.
        button("直接")->click();
        wait([&]() { return button("发送直接关节目标")->isEnabled(); }, "Loss test direct mode");
        live->setChecked(true);
        for (int i=0; i<20; ++i) { pump(); }
        using Switch = controller_manager_msgs::srv::SwitchController;
        auto switcher = probe->create_client<Switch>("/controller_manager/switch_controller");
        auto change_broadcaster = [&](bool enabled) {
            auto request = std::make_shared<Switch::Request>();
            request->strictness = Switch::Request::STRICT;
            request->activate_asap = true;
            request->timeout.sec = 2;
            if (enabled) { request->activate_controllers = {"joint_state_broadcaster"}; }
            else { request->deactivate_controllers = {"joint_state_broadcaster"}; }
            auto future = switcher->async_send_request(request);
            wait([&]() { return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready; },
                "Broadcaster service response");
            require(future.get()->ok, "Could not toggle actual broadcaster");
        };
        change_broadcaster(false);
        wait([&]() { return !live->isChecked() && !button("直接")->isEnabled(); },
            "Feedback loss did not disarm/disable UI");
        change_broadcaster(true);
        wait([&]() { return button("直接")->isEnabled(); }, "Feedback reconnect did not restore controls");
        require(!live->isChecked(), "Reconnect resumed old live target automatically");
        button("轨迹")->click();
        wait([&]() { return button("规划关节目标")->isEnabled(); }, "Loss test return to trajectory");
        std::cout << "PASS: real feedback loss/reconnect and no automatic rearming\n";

        joint->setValue(joint->value() + 0.02);
        const double planned_end = joint->value();
        button("规划关节目标")->click();
        wait([&]() { return button("执行")->isEnabled(); }, "Joint plan failed");
        joint->setValue(planned_end + 0.06);
        method->setCurrentIndex(1);
        button("执行")->click();
        wait([&]() { return button("规划关节目标")->isEnabled() && !button("执行")->isEnabled(); },
            "Immediate endpoint did not finish");
        require(std::abs(actual.at(joint_name) - planned_end) < 0.001,
            "Immediate execution used edited inputs instead of stored endpoint");
        button("规划关节目标")->click();
        wait([&]() { return button("执行")->isEnabled(); }, "Replan failed");
        button("取消规划")->click();
        wait([&]() { return button("规划关节目标")->isEnabled() && !button("执行")->isEnabled(); },
            "Clear plan failed");
        std::cout << "PASS: cached endpoint, restored mode and cancel plan\n";
        const auto reset_before = commands;
        x->setValue(x->value() + 0.02);
        button("复位目标")->click();
        for (int i=0; i<20; ++i) { pump(); }
        require(commands == reset_before, "Target reset sent a direct movement command");
        const auto image_path = qEnvironmentVariable("ARM_GUI_TEST_IMAGE");
        if (!image_path.isEmpty()) {
            window.findChild<QTabWidget *>()->setCurrentIndex(3);
            application.processEvents();
            window.grab().save(image_path);
        }
        require(window.findChild<QCheckBox *>("live_grasp") &&
            window.findChild<QPushButton *>("plan_grasp"), "Grasp UI missing");
        joint->setValue(joint->value() + 0.25);
        method->setCurrentIndex(0);
        button("规划关节目标")->click();
        wait([&]() { return button("执行")->isEnabled(); }, "Shutdown plan failed");
        button("执行")->click();
        wait([&]() { return button("停止")->isEnabled(); }, "Execution did not become cancelable");
        window.close();
        wait([&]() { return window.findChild<QLabel *>("operation")->text().startsWith("已停止"); },
            "Closing did not cancel execution");
        std::cout << "PASS: reset without motion and confirmed cancellation on close\n";
    } catch (const std::exception & error) {
        // Failure evidence distinguishes a GUI assertion from motion rejection or stale test observations.
        std::cerr << "FAIL: " << error.what() << "\n";
        std::cerr << "Last direct status: " << last_direct_status << "\nFeedback:";
        std::cerr << "\nNamespace=" << ros->get_namespace() << " prefix=" << arm_prefix
                  << " action_ready=" << ros->is_move_arm_server_available() << "\n";
        try {
            const auto pose = ros->read_tool_pose(arm_prefix + "base_link", arm_prefix + "tool0");
            std::cerr << "TF available: " << pose[0] << "," << pose[1] << "," << pose[2] << "\n";
        } catch (const std::exception & tf_error) { std::cerr << "TF error: " << tf_error.what() << "\n"; }
        for (const auto label : window.findChildren<QLabel *>()) {
            if (!label->text().isEmpty()) { std::cerr << "LABEL " << label->objectName().toStdString() << ": " << label->text().toStdString() << "\n"; }
        }
        for (const auto & [name, value] : actual) { std::cerr << " " << name << "=" << value; }
        std::cerr << "\nLast target:";
        for (const auto value : last_target) { std::cerr << " " << value; }
        std::cerr << "\n";
        result = 1;
        window.close();
        for (int i=0; i<40; ++i) { pump(); }
    }
    window.attach_ros_node(nullptr);
    executor.remove_node(ros);
    executor.remove_node(probe);
    ros.reset();
    rclcpp::shutdown();
    return result;
}

