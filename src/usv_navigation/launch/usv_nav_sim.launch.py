import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    nav_share = get_package_share_directory('usv_navigation')
    sim_share = get_package_share_directory('usv_gazebo_sim')

    default_params = os.path.join(nav_share, 'config', 'nav2_params.yaml')
    default_rviz = os.path.join(nav_share, 'rviz', 'usv_nav2.rviz')
    canal_sim_launch = os.path.join(sim_share, 'launch', 'canal_sim.launch.py')

    headless = LaunchConfiguration('headless')
    software_gl = LaunchConfiguration('software_gl')
    world = LaunchConfiguration('world')
    rviz = LaunchConfiguration('rviz')
    enable_mission = LaunchConfiguration('enable_mission')
    controller_mode = LaunchConfiguration('controller_mode')
    enable_camera_bridge = LaunchConfiguration('enable_camera_bridge')
    enable_trip_logger = LaunchConfiguration('enable_trip_logger')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')

    use_mppi = PythonExpression(["'", controller_mode, "' == 'mppi'"])
    use_ilos_mrpp = PythonExpression(["'", controller_mode, "' == 'ilos_mrpp'"])
    use_camera_bridge = PythonExpression(["'", enable_camera_bridge, "'.lower() == 'true'"])
    no_camera_bridge = PythonExpression(["'", enable_camera_bridge, "'.lower() != 'true'"])

    lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo Harmonic without GUI (-s).',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='',
            description='Optional override path to Gazebo Harmonic SDF world file.',
        ),
        DeclareLaunchArgument(
            'software_gl',
            default_value='false',
            description='Enable LIBGL_ALWAYS_SOFTWARE=1 fallback for WSLg iGPU.',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Launch RViz2 with USV Nav2 configuration.',
        ),
        DeclareLaunchArgument(
            'enable_mission',
            default_value='true',
            description='Launch autonomous mission_manager (C* + IACO + 360 scan).',
        ),
        DeclareLaunchArgument(
            'controller_mode',
            default_value='mppi',
            choices=['mppi', 'ilos_mrpp'],
            description=(
                "Trajectory tracking controller mode: 'mppi' (Nav2 MPPIController) "
                "or 'ilos_mrpp' (Bidirectional ILOS + MRPP + Co-axial Visual Servoing)."
            ),
        ),
        DeclareLaunchArgument(
            'enable_camera_bridge',
            default_value='true',
            description=(
                'Run camera_pan_bridge (servo dry-run + obstacle contours/shadow + rear gate) '
                'exactly like the real boat; the sim camera then only renders env_state.'
            ),
        ),
        DeclareLaunchArgument(
            'enable_trip_logger',
            default_value='true',
            description='Record USV trajectory to ~/usv_data/trips/trip_*.{csv,geojson,json}.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock (/clock).',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Full path to Nav2 parameters YAML file.',
        ),

        # AMD Radeon iGPU hint on WSLg for RViz2 / Gazebo
        SetEnvironmentVariable(name='MESA_D3D12_DEFAULT_ADAPTER_NAME', value='AMD'),

        # 1. Gazebo Harmonic Canal World + ros_gz_bridge + thruster_mixer
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(canal_sim_launch),
            launch_arguments={
                'world': world,
                'headless': headless,
                'software_gl': software_gl,
                'use_sim_time': use_sim_time,
            }.items(),
        ),

        # 2. Static map -> odom transform (zero-drift local datum in simulation)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom_broadcaster',
            output='screen',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'map',
                '--child-frame-id', 'odom',
            ],
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        # 3. Simulated Camera (renders env_state: trash, shore + obstacle contours; no LiDAR)
        Node(
            package='usv_navigation',
            executable='sim_camera_perception',
            name='sim_camera_perception',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'publish_mount_state': False,
                'publish_costmap_cloud': False,
            }],
            condition=IfCondition(use_camera_bridge),
        ),
        # 3-legacy. Sim camera owns mount state + builds /camera_obstacles itself (bridge off)
        Node(
            package='usv_navigation',
            executable='sim_camera_perception',
            name='sim_camera_perception',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(no_camera_bridge),
        ),
        # 3b. Real-boat perception path in simulation: ST3215 driver in dry-run (kinematic servo)
        Node(
            package='usv_navigation',
            executable='camera_pan_bridge',
            name='camera_pan_bridge',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': use_sim_time,
                    'external_mount_driver': False,
                    'publish_camera_tf': True,
                    'force_dry_run': True,
                    'enable_standalone_sweep': False,
                },
            ],
            condition=IfCondition(use_camera_bridge),
        ),

        # 4. Nav2 Core Stack (MPPI / guidance_node -> /cmd_vel_nav -> reverse_gate -> /cmd_vel)
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            remappings=[('cmd_vel', '/cmd_vel_nav'), ('/cmd_vel', '/cmd_vel_nav')],
            condition=IfCondition(use_mppi),
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            remappings=[('cmd_vel', '/cmd_vel_mppi_unused')],
            condition=IfCondition(use_ilos_mrpp),
        ),
        Node(
            package='usv_navigation',
            executable='guidance_node',
            name='guidance_node',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': use_sim_time,
                    'enabled': True,
                    'auto_on_start': True,
                    'cmd_vel_topic': '/cmd_vel_nav',
                },
            ],
            condition=IfCondition(use_ilos_mrpp),
        ),
        Node(
            package='usv_navigation',
            executable='reverse_gate',
            name='reverse_gate',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': use_sim_time,
                    'auto_on_start': True,
                },
            ],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            remappings=[('cmd_vel', '/cmd_vel_nav'), ('/cmd_vel', '/cmd_vel_nav')],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': use_sim_time,
                    'default_nav_to_pose_bt_xml': os.path.join(
                        nav_share, 'config', 'usv_nav_to_pose_bt.xml'
                    ),
                    'default_nav_through_poses_bt_xml': os.path.join(
                        nav_share, 'config', 'usv_nav_through_poses_bt.xml'
                    ),
                },
            ],
        ),
        TimerAction(
            period=4.0,
            actions=[
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_navigation',
                    output='screen',
                    parameters=[
                        {'use_sim_time': use_sim_time},
                        {'autostart': True},
                        {'bond_timeout': 30.0},
                        {'attempt_respawn_reconnection': True},
                        {'node_names': lifecycle_nodes},
                    ],
                ),
            ],
        ),

        # 5. Autonomous USV Mission Manager (C* Coverage + IACO Stage 1/2 + 360 Scan)
        Node(
            package='usv_navigation',
            executable='mission_manager',
            name='mission_manager',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time, 'auto_on_start': True}],
            condition=IfCondition(enable_mission),
        ),

        # 5b. Trip Logger (ghi hành trình mô phỏng vào ~/usv_data/trips/)
        Node(
            package='usv_navigation',
            executable='trip_logger',
            name='trip_logger',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'trip_mode': 'sim'}],
            condition=IfCondition(enable_trip_logger),
        ),

        # 6. RViz2 Visualization
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', default_rviz],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(rviz),
        ),
    ])
