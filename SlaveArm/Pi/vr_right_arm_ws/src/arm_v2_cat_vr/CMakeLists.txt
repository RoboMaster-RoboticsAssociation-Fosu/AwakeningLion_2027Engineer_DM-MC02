cmake_minimum_required(VERSION 3.16)
project(arm_v2_cat_vr)
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(joint_trajectory_controller REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)
find_package(arm_v2_cat_interfaces REQUIRED)
find_package(arm_v2_cat_description REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)
# The RViz marker-client workaround below is tied to this upstream class layout.
find_package(interactive_markers 2.5.5 EXACT REQUIRED)

set(RIGHT_ARM_PLANNER_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../planner"
    CACHE PATH "Independent right-arm core source and model")
add_subdirectory("${RIGHT_ARM_PLANNER_SOURCE_DIR}" standalone_core)
# Expose the planner's exact collision meshes to the desktop numerical plant.
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 REQUIRED)
set_target_properties(right_arm_planner PROPERTIES POSITION_INDEPENDENT_CODE ON)
pybind11_add_module(right_arm_sim_contacts NO_EXTRAS src/simulation_contacts.cpp)
target_link_libraries(right_arm_sim_contacts PRIVATE right_arm_planner)
ament_get_python_install_dir(python_install_dir)
install(TARGETS right_arm_sim_contacts LIBRARY DESTINATION ${python_install_dir})
add_executable(right_arm src/right_arm.cpp src/panel_planning.cpp ../arm_v2_cat_motion/src/grasp_geometry.cpp)
target_include_directories(right_arm PRIVATE ../arm_v2_cat_motion/src)
target_link_libraries(right_arm Qt5::Core right_arm_planner)
ament_target_dependencies(right_arm ament_index_cpp rclcpp controller_manager_msgs
  joint_trajectory_controller trajectory_msgs sensor_msgs std_msgs visualization_msgs
  arm_v2_cat_interfaces rclcpp_action geometry_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs)
install(TARGETS right_arm right_arm_plan DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES
  "${RIGHT_ARM_PLANNER_SOURCE_DIR}/model/right.urdf"
  "${RIGHT_ARM_PLANNER_SOURCE_DIR}/model/right.srdf"
  "${RIGHT_ARM_PLANNER_SOURCE_DIR}/model/policy.yaml"
  DESTINATION share/${PROJECT_NAME}/model)
# Build the original Qt controls and joint rings against only the native VR interfaces.
add_executable(right_arm_panel ../arm_v2_cat_gui/src/gui_main.cpp)
target_compile_features(right_arm_panel PRIVATE cxx_std_17)
target_compile_definitions(right_arm_panel PRIVATE ARM_VR_STANDALONE_UI ARM_CONFIG_PACKAGE="arm_v2_cat_vr")
target_link_libraries(right_arm_panel Qt5::Widgets yaml-cpp)
ament_target_dependencies(right_arm_panel arm_v2_cat_description ament_index_cpp rclcpp rclcpp_action arm_v2_cat_interfaces
  sensor_msgs geometry_msgs visualization_msgs interactive_markers std_msgs std_srvs urdf tf2 tf2_ros)
add_executable(right_arm_joint_rings ../arm_v2_cat_direct_control/src/joint_ring_node.cpp)
target_compile_features(right_arm_joint_rings PRIVATE cxx_std_17)
target_compile_definitions(right_arm_joint_rings PRIVATE ARM_VR_STANDALONE_UI ARM_CONFIG_PACKAGE="arm_v2_cat_vr")
target_link_libraries(right_arm_joint_rings yaml-cpp)
ament_target_dependencies(right_arm_joint_rings arm_v2_cat_description ament_index_cpp rclcpp arm_v2_cat_interfaces sensor_msgs std_msgs urdf
  interactive_markers geometry_msgs visualization_msgs tf2 tf2_geometry_msgs)
# BEGIN TEMPORARY WORKAROUND: preserve the original InteractiveMarkerClient fix
# for interactive_markers 2.5.5; remove with the version pin after upstream validation.
add_library(right_arm_marker_client_fix SHARED ../arm_v2_cat_gui/src/interactive_marker_client_fix.cpp)
target_compile_features(right_arm_marker_client_fix PRIVATE cxx_std_17)
ament_target_dependencies(right_arm_marker_client_fix rclcpp interactive_markers)
install(TARGETS right_arm_marker_client_fix LIBRARY DESTINATION lib)
# END TEMPORARY WORKAROUND.
install(TARGETS right_arm_panel right_arm_joint_rings DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  add_executable(right_arm_panel_test ../arm_v2_cat_gui/test/gui_mock_test.cpp)
  target_compile_features(right_arm_panel_test PRIVATE cxx_std_17)
  target_compile_definitions(right_arm_panel_test PRIVATE ARM_VR_STANDALONE_UI ARM_CONFIG_PACKAGE="arm_v2_cat_vr")
  target_link_libraries(right_arm_panel_test Qt5::Widgets yaml-cpp)
  ament_target_dependencies(right_arm_panel_test arm_v2_cat_description ament_index_cpp rclcpp rclcpp_action arm_v2_cat_interfaces
    sensor_msgs geometry_msgs visualization_msgs interactive_markers std_msgs std_srvs urdf tf2 tf2_ros controller_manager_msgs)
  install(TARGETS right_arm_panel_test DESTINATION lib/${PROJECT_NAME})
endif()
add_library(right_arm_planning_panel SHARED src/rviz_planning_panel.cpp)
target_compile_features(right_arm_planning_panel PRIVATE cxx_std_17)
target_link_libraries(right_arm_planning_panel Qt5::Widgets)
ament_target_dependencies(right_arm_planning_panel rclcpp rclcpp_action arm_v2_cat_interfaces geometry_msgs
  pluginlib rviz_common std_msgs std_srvs)
pluginlib_export_plugin_description_file(rviz_common rviz_plugins.xml)
install(TARGETS right_arm_planning_panel LIBRARY DESTINATION lib)
ament_package()
