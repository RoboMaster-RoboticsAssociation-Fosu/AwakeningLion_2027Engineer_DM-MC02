"""Headless actors owned by the H7-selected session on the robot computer."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import Shutdown
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description=Path(get_package_share_directory('arm_v2_cat_description'))/'urdf/right_arm.urdf.xacro'
    # Reserve scheduling capacity for the USB bridge and the torque process on
    # the four-core board. Heavy planning and drawing can share the other CPUs.
    cpus = sorted(os.sched_getaffinity(0))
    display_cpu = 'taskset -c ' + ','.join(map(str, cpus[:-2])) if len(cpus) >= 4 else ''
    effort_cpu = f'taskset -c {cpus[-1]}' if len(cpus) >= 4 else ''
    return LaunchDescription([
        Node(package='right_arm_impedance_sim',executable='display_link',prefix=display_cpu,parameters=[{'role':'board','desktop_robot_model':True,
             'host':os.environ.get('ARM_DISPLAY_HOST','10.42.0.1')}],output='screen'),
        Node(package='robot_state_publisher',executable='robot_state_publisher',prefix=display_cpu,
             parameters=[{'robot_description':ParameterValue(Command(['xacro ',str(description),' visual_mesh_dir:=visual_reduced']),value_type=str)}],
             remappings=[('joint_states','/right/comparison_observed_joints')]),
        Node(package='arm_v2_cat_vr',executable='right_arm',prefix=display_cpu,parameters=[{'tool_only':True,
             'impedance_simulation':True,'external_control':False,'enable_vr_tcp':False}],
             on_exit=Shutdown(reason='Pi planner exited')),
        Node(package='right_arm_impedance_sim',executable='cartesian',prefix=display_cpu,namespace='impedance_sim',
             parameters=[{'combined':True,'real_comparison':True,'predictive_effort':True,'pose':2,
                          'payload_kg':0.,'estimated_kg':0.}]),
        Node(package='right_arm_impedance_sim',executable='operator_sync',prefix=display_cpu,parameters=[{'role':'board'}]),
        Node(package='right_arm_impedance_sim',executable='h7_compare',prefix=effort_cpu,parameters=[{'pi_host':'127.0.0.1'}],
             on_exit=Shutdown(reason='Local H7 controller exited')),
    ])
