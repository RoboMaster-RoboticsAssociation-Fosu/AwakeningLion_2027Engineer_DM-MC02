"""Physical right-arm desktop. Device feedback is relayed from Pi/H7."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory,get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package='right_arm_impedance_sim'
    graphics={'LD_PRELOAD':str(Path(get_package_prefix('arm_v2_cat_vr'))/'lib/libright_arm_marker_client_fix.so')}
    if Path('/dev/dxg').exists():
        graphics.update(GALLIUM_DRIVER=os.getenv('GALLIUM_DRIVER','d3d12'),
                        MESA_D3D12_DEFAULT_ADAPTER_NAME=os.getenv('MESA_D3D12_DEFAULT_ADAPTER_NAME','NVIDIA'))
    description=Path(get_package_share_directory('arm_v2_cat_description'))/'urdf/right_arm.urdf.xacro'
    return LaunchDescription([
        DeclareLaunchArgument('known_payload_kg',default_value='0.0'),
        DeclareLaunchArgument('pi_host',default_value='10.42.0.1'),
        DeclareLaunchArgument('rviz',default_value='true'),DeclareLaunchArgument('gui',default_value='true'),
        Node(package='right_arm_impedance_sim',executable='display_link',parameters=[{'role':'desktop',
             'host':LaunchConfiguration('pi_host'),'port':18793,'host_control_permission':True}],output='screen',
             remappings=[('/right/comparison_observed_joints','/desktop/board_joints'),
                         ('/tf','/desktop/board_tf'),('/tf_static','/desktop/board_tf_static'),
                         ('/robot_description','/desktop/board_description'),
                         ('/right/comparison_notice','/desktop/board_notice'),
                         ('/right/tool_permission','/desktop/board_permission')]),
        Node(package='robot_state_publisher',executable='robot_state_publisher',
             parameters=[{'robot_description':ParameterValue(Command(['xacro ',str(description),
                          ' visual_mesh_dir:=visual_reduced']),value_type=str)}],
             remappings=[('joint_states','/right/comparison_observed_joints')]),
        Node(package=package,executable='operator_sync',output='screen',parameters=[{'role':'desktop',
             'host_control_permission':True,
             'pi_host':LaunchConfiguration('pi_host'),'known_payload_kg':ParameterValue(LaunchConfiguration('known_payload_kg'),value_type=float)}]),
        Node(package='arm_v2_cat_vr',executable='right_arm_joint_rings',namespace='right',
             condition=IfCondition(LaunchConfiguration('gui')), parameters=[{'arm_prefix':'right_'}],
             remappings=[('joint_states','/right/comparison_observed_joints'),('robot_description','/robot_description')]),
        Node(package='arm_v2_cat_vr',executable='right_arm_panel',namespace='right',condition=IfCondition(LaunchConfiguration('gui')),
             parameters=[{'arm_prefix':'right_','host_control_permission':True,'pi_display':True,'preview_from_feedback':True,
                          'observation_topic':'/right/comparison_notice'}],
             remappings=[('joint_states','/right/comparison_observed_joints'),('robot_description','/robot_description'),
                         ('live_tool_target','/desktop/tool'),('gripper_opening','/desktop/opening')]),
        Node(package='rviz2',executable='rviz2',namespace='impedance_sim',additional_env=graphics,remappings=[('/right/gripper_opening','/desktop/opening')],
             arguments=['-d',str(Path(__file__).resolve().parents[1]/'config/desktop_hardware.rviz')],condition=IfCondition(LaunchConfiguration('rviz')),
             on_exit=Shutdown(reason='RViz closed')),
    ])
