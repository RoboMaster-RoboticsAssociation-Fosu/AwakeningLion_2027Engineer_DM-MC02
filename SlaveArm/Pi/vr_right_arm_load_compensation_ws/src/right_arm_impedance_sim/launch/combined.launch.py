"""One measured joint stream for the ROS planner, Qt controls, VR and impedance RViz."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    def include(package, name, args):
        path = Path(get_package_share_directory(package)) / 'launch' / name
        return GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), launch_arguments=args.items())])

    return LaunchDescription([
        DeclareLaunchArgument('mpc_profile', default_value=''),
        DeclareLaunchArgument('wired_preview', default_value='false'),
        DeclareLaunchArgument('position_drive', default_value=''),
        DeclareLaunchArgument('pose', default_value='2'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('enable_vr_tcp', default_value='true'),
        DeclareLaunchArgument('ros_domain_id', default_value=os.environ.get('ROS_DOMAIN_ID', '181')),
        include('arm_v2_cat_vr', 'right_arm.launch.py', {
            'impedance_simulation':'true', 'external_control':'false', 'rviz':'false',
            'load_compensation_preview':PythonExpression(["'", LaunchConfiguration('position_drive'),
                                                          "' == 'load_compensation'"]),
            'gui':LaunchConfiguration('gui'), 'enable_vr_tcp':LaunchConfiguration('enable_vr_tcp'),
            'ros_domain_id':LaunchConfiguration('ros_domain_id')}),
        include('right_arm_impedance_sim', 'preview.launch.py', {
            'mpc_profile':LaunchConfiguration('mpc_profile'),
            'wired_preview':LaunchConfiguration('wired_preview'),
            'position_drive':LaunchConfiguration('position_drive'),
            'combined':'true', 'mode':'cartesian', 'rviz':LaunchConfiguration('rviz'),
            'pose':LaunchConfiguration('pose'), 'feedback_topic':'/joint_states',
            'tf_topic':'/tf', 'static_tf_topic':'/tf_static'}),
    ])
