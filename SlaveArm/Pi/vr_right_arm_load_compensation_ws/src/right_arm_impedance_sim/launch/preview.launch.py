"""Independent ROS graph for the measured-gravity simulators."""
import os
import shlex
from pathlib import Path
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package='right_arm_impedance_sim'
    share=Path(get_package_share_directory(package))
    remaps=[('/tf', LaunchConfiguration('tf_topic')),('/tf_static', LaunchConfiguration('static_tf_topic'))]
    ns='impedance_sim'
    # WSLg can select llvmpipe even with a functioning DXG adapter. Select the
    # hardware Gallium driver for RViz only and honor explicit user overrides.
    graphics = {}
    wsl_lib = '/usr/lib/wsl/lib'
    if Path('/dev/dxg').exists() and Path(wsl_lib, 'libd3d12.so').is_file():
        graphics = {
            'GALLIUM_DRIVER': os.environ.get('GALLIUM_DRIVER', 'd3d12'),
            'MESA_D3D12_DEFAULT_ADAPTER_NAME': os.environ.get('MESA_D3D12_DEFAULT_ADAPTER_NAME', 'NVIDIA'),
            'LD_LIBRARY_PATH': os.pathsep.join([wsl_lib, os.environ.get('LD_LIBRARY_PATH', '')]),
        }
    if os.environ.get('RIGHT_ARM_MARKER_CLIENT'):
        graphics['LD_PRELOAD'] = os.environ['RIGHT_ARM_MARKER_CLIENT']
    return LaunchDescription([
        DeclareLaunchArgument('mpc_profile',default_value=''),
        DeclareLaunchArgument('wired_preview',default_value='false'),
        DeclareLaunchArgument('position_drive',default_value=''),
        DeclareLaunchArgument('predictive_effort',default_value='false'),
        DeclareLaunchArgument('real_comparison',default_value='false'),
        DeclareLaunchArgument('combined',default_value='false'),
        DeclareLaunchArgument('tf_topic',default_value='tf'),
        DeclareLaunchArgument('static_tf_topic',default_value='tf_static'),
        DeclareLaunchArgument('feedback_topic',default_value='joint_states'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('mode',default_value='equilibrium',choices=['equilibrium','cartesian']),
        DeclareLaunchArgument('pose',default_value='2'),
        DeclareLaunchArgument('payload_kg',default_value='0.4'),
        DeclareLaunchArgument('estimated_kg',default_value=LaunchConfiguration('payload_kg')),
        Node(package='robot_state_publisher',executable='robot_state_publisher',namespace=ns,
             condition=UnlessCondition(LaunchConfiguration('combined')), remappings=remaps,parameters=[{'robot_description':(share/'model/right.urdf').read_text()}]),
        Node(package=package,executable=LaunchConfiguration('mode'),namespace=ns,
             prefix=shlex.quote(os.environ['RIGHT_ARM_SIM_PYTHON']) if 'RIGHT_ARM_SIM_PYTHON' in os.environ else '',
             remappings=[('joint_states',LaunchConfiguration('feedback_topic'))],parameters=[{
            'mpc_profile':ParameterValue(LaunchConfiguration('mpc_profile'),value_type=str),
            'wired_preview':ParameterValue(LaunchConfiguration('wired_preview'),value_type=bool),
            'position_drive':ParameterValue(LaunchConfiguration('position_drive'),value_type=str),
            'predictive_effort':ParameterValue(LaunchConfiguration('predictive_effort'),value_type=bool),
            'real_comparison':ParameterValue(LaunchConfiguration('real_comparison'),value_type=bool),
            'combined':ParameterValue(LaunchConfiguration('combined'),value_type=bool),
            'pose':ParameterValue(LaunchConfiguration('pose'),value_type=int),
            **{k:ParameterValue(LaunchConfiguration(k),value_type=float) for k in ('payload_kg','estimated_kg')}}]),
        Node(package='rviz2',executable='rviz2',namespace=ns,remappings=remaps, additional_env=graphics, on_exit=Shutdown(reason='RViz closed'),
             arguments=['-d',PythonExpression(["'", str(share/'config/'),  "/' + ('mpc.rviz' if '", LaunchConfiguration('mpc_profile'), "' else 'comparison.rviz' if '",
                                LaunchConfiguration('real_comparison'), "'.lower() == 'true' else 'load_compensation.rviz' if '",
                                LaunchConfiguration('position_drive'), "' else 'cartesian.rviz' if '",
                                LaunchConfiguration('mode'), "' == 'cartesian' else 'impedance.rviz')"])],condition=IfCondition(LaunchConfiguration('rviz')))])
