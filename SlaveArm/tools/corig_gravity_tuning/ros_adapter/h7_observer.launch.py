"""Launch hardware observation with the actual model and TF, in a dedicated ROS domain."""
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _nodes(context):
    description = Path(get_package_share_directory('arm_v2_cat_description'))
    robot = ParameterValue(Command(['xacro ', str(description / 'urdf/right_arm.urdf.xacro'),
                                    ' visual_mesh_dir:=visual_reduced']), value_type=str)
    rviz = Node(package='rviz2', executable='rviz2',
                condition=IfCondition(LaunchConfiguration('rviz')),
                arguments=['-d', str(Path(__file__).parent / 'h7_observer.rviz')], output='screen')
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot}], output='screen'),
        ExecuteProcess(cmd=[sys.executable, str(Path(__file__).parent / 'h7_observer.py'), '--ros-args',
                            '-p', ['pi_host:=', LaunchConfiguration('host')],
                            '-p', ['pi_web_port:=', LaunchConfiguration('web_port')]], output='screen'),
        RegisterEventHandler(OnProcessExit(target_action=rviz,
                                           on_exit=[EmitEvent(event=Shutdown(reason='RViz closed'))])),
        rviz,
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('arm_v2_cat_vr'))
    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='10.42.0.1'),
        DeclareLaunchArgument('web_port', default_value='8080'),
        DeclareLaunchArgument('rviz', default_value='true'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '77'),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('CYCLONEDDS_URI', (share / 'config/local_cyclonedds.xml').as_uri()),
        OpaqueFunction(function=_nodes),
    ])
