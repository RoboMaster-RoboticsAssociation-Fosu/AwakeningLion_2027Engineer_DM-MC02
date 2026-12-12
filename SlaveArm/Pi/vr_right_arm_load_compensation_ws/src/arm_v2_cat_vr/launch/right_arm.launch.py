"""Launch the right-arm simulation, shared actuator owner and standard RViz displays."""
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory("arm_v2_cat_vr"))
    description = Path(get_package_share_directory("arm_v2_cat_description"))
    runtime = yaml.safe_load((share / "config/runtime.yaml").read_text())["launch"]
    robot_description = ParameterValue(Command([
        "xacro ", str(description / "urdf/right_arm.urdf.xacro"),
        " visual_mesh_dir:=", LaunchConfiguration("visual_mesh_dir"),
    ]), value_type=str)
    gpu = {"LD_PRELOAD": str(Path(get_package_prefix("arm_v2_cat_vr")) / "lib/libright_arm_marker_client_fix.so")}
    shared = [("joint_states", "/joint_states"), ("robot_description", "/robot_description")]
    controls = []
    for executable in ("right_arm_joint_rings", "right_arm_panel"):
        panel = executable == "right_arm_panel"
        feedback = [("joint_states", LaunchConfiguration("panel_joint_states")), shared[1]] if panel else shared
        options = ({"tool_only": ParameterValue(LaunchConfiguration("tool_only"), value_type=bool),
                    "observation_topic": ParameterValue(LaunchConfiguration("panel_observation_topic"), value_type=str)}
                   if panel else {})
        controls.append(Node(package="arm_v2_cat_vr", executable=executable, namespace="right",
            parameters=[{**options, "arm_prefix": "right_", "preview_from_feedback":
                         ParameterValue(PythonExpression(["'", LaunchConfiguration("external_control"),
                             "'.lower() == 'true' or '", LaunchConfiguration("impedance_simulation"),
                             "'.lower() == 'true'"]), value_type=bool)}],
            remappings=feedback, output="screen",
            condition=IfCondition(LaunchConfiguration("gui") if panel else PythonExpression([
                "'", LaunchConfiguration("gui"), "'.lower()=='true' and '",
                LaunchConfiguration("tool_only"), "'.lower()!='true'"]))))
    if Path("/dev/dxg").exists():
        gpu["GALLIUM_DRIVER"] = os.environ.get("GALLIUM_DRIVER", "d3d12")
        gpu["MESA_D3D12_DEFAULT_ADAPTER_NAME"] = os.environ.get("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA")
    # Use the local simulation profile unless the caller supplied its own transport.
    local_transport = []
    if (runtime["rmw_implementation"] == "rmw_cyclonedds_cpp" and
            runtime["discovery_range"] == "LOCALHOST" and not os.environ.get("CYCLONEDDS_URI")):
        local_transport.append(SetEnvironmentVariable(
            "CYCLONEDDS_URI", (share / "config/local_cyclonedds.xml").as_uri()))
    external = LaunchConfiguration("external_control")
    impedance = LaunchConfiguration("impedance_simulation")
    # Only the generic position simulation needs ros2_control. External H7 and
    # simulated torque integration each supply their own measured feedback.
    generic = IfCondition(PythonExpression(["'", external, "'.lower() != 'true' and '", impedance, "'.lower() != 'true'"]))
    rviz = Node(package="rviz2", executable="rviz2", output="screen", additional_env=gpu,
        condition=IfCondition(LaunchConfiguration("rviz")), arguments=["-d", str(share / "config/right_arm.rviz")])
    return LaunchDescription([
        DeclareLaunchArgument("impedance_simulation", default_value="false"),
        DeclareLaunchArgument("load_compensation_preview", default_value="false"),
        DeclareLaunchArgument("tool_only", default_value="false"),
        DeclareLaunchArgument("external_control", default_value="false"),
        DeclareLaunchArgument("enable_vr_tcp", default_value="false"),
        DeclareLaunchArgument("external_speed_scale", default_value="1.0"),
        DeclareLaunchArgument("panel_joint_states", default_value="/joint_states"),
        DeclareLaunchArgument("panel_observation_topic", default_value=""),
        DeclareLaunchArgument("display_joint_states", default_value="/joint_states"),
        DeclareLaunchArgument("stop_on_rviz_exit", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("visual_mesh_dir", default_value="visual_reduced",
                              choices=["visual_reduced", "visual_merged"]),
        DeclareLaunchArgument("ros_domain_id", default_value="75"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("ros_domain_id")),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", runtime["rmw_implementation"]),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", runtime["discovery_range"]),
        *local_transport,
        Node(package="controller_manager", executable="ros2_control_node", name="controller_manager",
             parameters=[str(share / "config/controllers.yaml")], condition=generic,
             remappings=[("/controller_manager/robot_description", "/robot_description")], output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description, "publish_frequency": 200.0}],
             remappings=[("joint_states", LaunchConfiguration("display_joint_states"))], output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "right_joint_position_controller",
                        "--controller-manager", "/controller_manager"], output="screen", condition=generic),
        Node(package="arm_v2_cat_vr", executable="right_arm", output="screen",
             parameters=[{"tool_only": ParameterValue(LaunchConfiguration("tool_only"),value_type=bool),
                          "external_control": ParameterValue(external, value_type=bool),
                          "impedance_simulation": ParameterValue(impedance, value_type=bool),
                          "load_compensation_preview": ParameterValue(LaunchConfiguration("load_compensation_preview"), value_type=bool),
                          "enable_vr_tcp": ParameterValue(LaunchConfiguration("enable_vr_tcp"), value_type=bool),
                          "external_speed_scale": ParameterValue(LaunchConfiguration("external_speed_scale"), value_type=float)}]),
        *controls,
        RegisterEventHandler(OnProcessExit(target_action=rviz, on_exit=[
            EmitEvent(event=Shutdown(reason="RViz closed"),
                      condition=IfCondition(LaunchConfiguration("stop_on_rviz_exit")))])),
        rviz,
    ])
