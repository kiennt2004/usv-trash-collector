import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_gz_sim(context, *args, **kwargs):
    pkg_share = get_package_share_directory('usv_gazebo_sim')
    default_world = os.path.join(pkg_share, 'worlds', 'canal_usv.sdf')

    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    software_gl = LaunchConfiguration('software_gl').perform(context).lower() == 'true'
    world_path = LaunchConfiguration('world').perform(context) or default_world

    cmd = ['gz', 'sim', '-r']
    if headless:
        cmd.append('-s')
    cmd.append(world_path)

    actions = [
        SetEnvironmentVariable(name='MESA_D3D12_DEFAULT_ADAPTER_NAME', value='AMD'),
    ]
    if software_gl:
        actions.append(SetEnvironmentVariable(name='LIBGL_ALWAYS_SOFTWARE', value='1'))

    actions.append(
        ExecuteProcess(
            cmd=cmd,
            output='screen',
        )
    )
    return actions


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('usv_gazebo_sim')
    default_world = os.path.join(pkg_share, 'worlds', 'canal_usv.sdf')
    bridge_config = os.path.join(pkg_share, 'config', 'ros_gz_bridge.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=default_world,
            description='Absolute path to Gazebo Harmonic SDF world file.',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo Harmonic server only (-s) without GUI.',
        ),
        DeclareLaunchArgument(
            'software_gl',
            default_value='false',
            description='Set LIBGL_ALWAYS_SOFTWARE=1 fallback if WSLg iGPU still hangs.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock (/clock) from Gazebo.',
        ),
        OpaqueFunction(function=_launch_gz_sim),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            output='screen',
            parameters=[
                {'config_file': bridge_config},
                {'use_sim_time': use_sim_time},
            ],
        ),
        Node(
            package='usv_gazebo_sim',
            executable='thruster_mixer',
            name='thruster_mixer',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                {'beam_m': 0.22},
                {'max_thrust_n': 12.0},
                {'min_thrust_n': -8.0},
            ],
        ),
    ])
