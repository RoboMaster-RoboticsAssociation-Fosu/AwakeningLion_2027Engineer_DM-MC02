#include <moveit/motion_planning_rviz_plugin/motion_planning_display.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <std_msgs/msg/empty.hpp>

namespace arm_v2_cat_gui
{

/**
 * Extends the standard MoveIt display to clear successfully executed previews.
 * Planning controls and looping playback retain the standard MoveIt behavior.
 */
class MotionPlanningDisplay : public moveit_rviz_plugin::MotionPlanningDisplay
{
protected:
    /** Subscribe after the base display initializes its ROS node and visualization. */
    void onInitialize() override
    {
        moveit_rviz_plugin::MotionPlanningDisplay::onInitialize();

        clear_trajectory_subscription_ = node_->create_subscription<std_msgs::msg::Empty>(
            "/clear_planned_trajectory", rclcpp::QoS(1),
            [this](std_msgs::msg::Empty::ConstSharedPtr) {
                // Scene changes belong to RViz's update loop, rather than the ROS callback.
                addMainLoopJob([this]() {
                    // A notification received before the robot model loads has nothing to clear.
                    if (getRobotModel()) {
                        dropVisualizedTrajectory();
                    }
                });
            });
    }

private:
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr clear_trajectory_subscription_;
};

}  // namespace arm_v2_cat_gui

PLUGINLIB_EXPORT_CLASS(arm_v2_cat_gui::MotionPlanningDisplay, rviz_common::Display)
