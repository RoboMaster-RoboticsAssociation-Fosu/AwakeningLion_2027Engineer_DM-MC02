"""Connect the independent single-arm ROS launch to the Pi/H7 driver."""
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    ros = Path(get_package_share_directory('arm_v2_cat_vr'))
    adapter = Path(__file__).parent
    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='10.42.0.1'),
        DeclareLaunchArgument('pi_tcp_port', default_value='18791'),
        DeclareLaunchArgument('local_tcp_port', default_value='18792'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('ros_domain_id', default_value='182'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(ros / 'launch/right_arm.launch.py')),
            launch_arguments={
                'external_control': 'true',
                'enable_vr_tcp': 'false',
                'external_speed_scale': '0.35',
                'display_joint_states': '/h7/display_joint_states',
                'stop_on_rviz_exit': 'true',
                'ros_domain_id': LaunchConfiguration('ros_domain_id'),
                'rviz': LaunchConfiguration('rviz'),
                'gui': LaunchConfiguration('gui'),
            }.items()),
        ExecuteProcess(cmd=[sys.executable, str(adapter / 'matrix_control.py'), '--ros-args',
                            '-p', ['pi_host:=', LaunchConfiguration('host')],
                            '-p', ['pi_port:=', LaunchConfiguration('pi_tcp_port')],
                            '-p', ['local_port:=', LaunchConfiguration('local_tcp_port')]], output='screen'),
    ])
