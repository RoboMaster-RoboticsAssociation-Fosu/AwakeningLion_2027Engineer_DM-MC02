"""Resident hardware planner, display and position transport for physical H7 grants."""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, NotSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package = 'right_arm_impedance_sim'
    cpus = sorted(os.sched_getaffinity(0))
    planner_cpu = ('taskset -c ' + ','.join(map(str, cpus))) if len(cpus) >= 4 else ''
    posture = LaunchConfiguration('posture_adjustment')
    return LaunchDescription([
        DeclareLaunchArgument('bridge_port', default_value='18791'),
        DeclareLaunchArgument('posture_adjustment', default_value='false'),
        Node(package=package, executable='h7_host_control', prefix=planner_cpu,
             parameters=[dict(pi_host='127.0.0.1', local_port=18794,
                              pi_port=ParameterValue(LaunchConfiguration('bridge_port'), value_type=int))],
             remappings=[('/h7/display_joint_states', '/right/comparison_observed_joints')],
             output='screen', on_exit=Shutdown(reason='H7 position transport exited')),
        Node(package='arm_v2_cat_vr', executable='right_arm', prefix=planner_cpu,
             parameters=[{'external_control': True, 'enable_vr_tcp': True, 'host_load_control': True,
                          'host_position_only': ParameterValue(NotSubstitution(posture), value_type=bool)}],
             output='screen', on_exit=Shutdown(reason='Right arm planner exited')),
        Node(package=package, executable='host_posture_node', prefix=planner_cpu,
             condition=IfCondition(posture), output='screen'),
        Node(package=package, executable='display_link', prefix=planner_cpu, output='screen',
             on_exit=Shutdown(reason='Operator link exited'),
             parameters=[{'role': 'board', 'desktop_robot_model': True,
                          'host_control_permission': True, 'port': 18793,
                          'host': os.environ.get('ARM_DISPLAY_HOST', '10.42.0.1')}]),
        Node(package=package, executable='operator_sync', prefix=planner_cpu, output='screen',
             on_exit=Shutdown(reason='Operator state relay exited'),
             parameters=[{'role': 'board'}]),
    ])
