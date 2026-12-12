// Convert the RViz cursor to a base-frame ray. Picking and dynamics share the same geometry on the simulator.
#include <cmath>
#include <QApplication>
#include <OgreCamera.h>
#include <OgreRay.h>
#include <OgreViewport.h>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include "right_arm_impedance_sim/msg/mouse_ray.hpp"

namespace impedance_ui {
using Ray = right_arm_impedance_sim::msg::MouseRay;
class Push : public rviz_common::Tool {
public:
  Push() {shortcut_key_ = 'p';}
  void onInitialize() override {
    setName("鼠标施力");
    auto node = context_->getRosNodeAbstraction().lock()->get_raw_node();
    publisher_ = node->create_publisher<Ray>("mouse_ray", 10);
  }
  void activate() override {setStatus("按住连杆表面拖动，松开卸力。方向与扭转模式可在阻抗面板选择。");}
  void deactivate() override {release();}
  void update(float wall_dt, float) override {
    if (!held_) return;
    // Refresh only while the button remains down, including a stationary held drag.
    if (!QApplication::mouseButtons().testFlag(Qt::LeftButton) || !QApplication::activeWindow()) {
      release();
    } else if ((elapsed_ += wall_dt) >= 0.08f) {
      publisher_->publish(last_);
      elapsed_ = 0;
    }
  }
  int processMouseEvent(rviz_common::ViewportMouseEvent &e) override {
    if (e.leftUp()) {release(); return Render;}
    if (!e.leftDown() && !(held_ && e.left())) return 0;
    auto *camera = e.panel->getViewController()->getCamera();
    const auto width = camera->getViewport()->getActualWidth();
    const auto height = camera->getViewport()->getActualHeight();
    if (!width || !height) return 0;
    const auto ray = camera->getCameraToViewportRay(float(e.x)/width, float(e.y)/height);
    Ogre::Vector3 base;
    Ogre::Quaternion rotation;
    if (!context_->getFrameManager()->getTransform(std::string("right_base_link"), base, rotation)) {
      release(); return 0;
    }
    auto origin = rotation.Inverse()*(ray.getOrigin()-base);
    auto direction = rotation.Inverse()*ray.getDirection();
    if (e.leftDown()) {start_y_ = e.y; held_ = true;}
    last_.origin.x = origin.x; last_.origin.y = origin.y; last_.origin.z = origin.z;
    last_.direction.x = direction.x; last_.direction.y = direction.y; last_.direction.z = direction.z;
    last_.screen_up = (start_y_-e.y)*2.*std::tan(camera->getFOVy().valueRadians()/2)/height;
    last_.phase = e.leftDown() ? Ray::DOWN : Ray::DRAG;
    publisher_->publish(last_);
    last_.phase = Ray::DRAG;
    elapsed_ = 0;
    return Render;
  }
private:
  void release() {
    if (held_) {last_.phase = Ray::UP; publisher_->publish(last_); held_ = false;}
  }
  rclcpp::Publisher<Ray>::SharedPtr publisher_;
  Ray last_;
  bool held_ = false;
  int start_y_ = 0;
  float elapsed_ = 0;
};
}  // namespace impedance_ui
PLUGINLIB_EXPORT_CLASS(impedance_ui::Push, rviz_common::Tool)
