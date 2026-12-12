#include "arm_control_window.hpp"
#include <thread>
using namespace arm_v2_cat;

/** Own Qt and ROS event loops; callbacks are executed on the Qt thread. */
int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    QApplication application(argc, argv);

    // Construct the ROS endpoint first, without spinning callbacks, so each
    // window selects its own persistent pose store before creating the widgets.
    std::unique_ptr<ArmControlWindow> window;

    auto ros_node = std::make_shared<GuiRosNode>(
        [&window](const JointState::SharedPtr message) {
            // spin_some() runs from the Qt event loop, so this is the Qt thread.
            window->update_joint_state(message);
        },
        [&window](const RobotModelInfo & robot_model) {
            // spin_some() runs from the Qt event loop, so this is the Qt thread.
            window->update_robot_model(robot_model);
        },
        [&window](bool active) {
            window->update_direct_mode(active);
        },
        [&window](const std::string & frame, const std::array<double, 6> & pose) {
            window->update_pose_target_inputs(frame, pose);
        },
        [&window](const std::string & frame, const std::array<double, 6> & pose) {
            window->update_energy_target_inputs(frame, pose);
        },
        [&window](bool ready) { window->update_control_ready(ready); },
        [&window](bool available) { window->update_plan_available(available); },
        [&window](bool enabled) { window->update_collision_check(enabled); },
        [&window](const std::string & source) { window->update_direct_source(source); },
        [&window](const std::string & message) { window->update_direct_status(message); });
    const std::string arm_namespace = ros_node->get_namespace();
    QCoreApplication::setApplicationName(QString::fromStdString("vr_right_arm" + arm_namespace).replace('/', '_'));
    window = std::make_unique<ArmControlWindow>();
    window->attach_ros_node(ros_node);
    if (arm_namespace == "/left" || arm_namespace == "/right") {
        window->setWindowTitle(arm_namespace == "/left" ? "左臂控制" : "右臂控制");
    }

    rclcpp::executors::SingleThreadedExecutor ros_executor;
    ros_executor.add_node(ros_node);

    // Precise timers avoid rounding the high-rate event pump into coarse GUI wakeups.
    QTimer ros_event_pump;
    ros_event_pump.setTimerType(Qt::PreciseTimer);
    QObject::connect(
        &ros_event_pump,
        &QTimer::timeout,
        [&ros_executor]() {
            // A launch shutdown must also stop the Qt event loop.
            if (!rclcpp::ok()) {
                QApplication::quit();
                return;
            }
            ros_executor.spin_some();
        });
    ros_event_pump.start(Settings("runtime.yaml").get<int>("gui.ros_pump_ms"));

    QTimer status_update_timer;
    QObject::connect(
        &status_update_timer,
        &QTimer::timeout,
        [&window, &ros_node]() {
            window->update_action_server_status(
                ros_node->is_move_arm_server_available());
            window->update_tool_pose();
        });
    status_update_timer.start(Settings("runtime.yaml").get<int>("gui.status_update_ms"));

    window->show();

    const int exit_code = application.exec();

    status_update_timer.stop();
    ros_event_pump.stop();
    // Closing may precede goal acknowledgement. Drain cancellation while the hidden window remains alive.
    const auto close_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(Settings("runtime.yaml").get<int>("gui.close_timeout_ms"));
    while (rclcpp::ok() && ros_node->shutdown_pending() &&
        std::chrono::steady_clock::now() < close_deadline) {
        ros_executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(Settings("runtime.yaml").get<int>("common.poll_interval_ms")));
    }
    window->attach_ros_node(nullptr);
    ros_executor.remove_node(ros_node);
    ros_node.reset();

    rclcpp::shutdown();
    return exit_code;
}
