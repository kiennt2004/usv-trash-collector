import os
from pathlib import Path

try:
    from ament_index_python.packages import (
        PackageNotFoundError,
        get_package_share_directory,
    )
except ImportError:  # pragma: no cover
    PackageNotFoundError = Exception  # type: ignore[assignment,misc]
    get_package_share_directory = None  # type: ignore[assignment]

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetParameter


def _resolve_usv_navigation_share() -> str:
    """Lấy thư mục share của usv_navigation (fallback về cây mã nguồn khi chạy pytest thuần)."""
    if get_package_share_directory is not None:
        try:
            return get_package_share_directory('usv_navigation')
        except PackageNotFoundError:
            pass
    return str(Path(__file__).resolve().parent.parent)


def generate_launch_description() -> LaunchDescription:
    nav_share = _resolve_usv_navigation_share()

    default_mavros_params = os.path.join(nav_share, 'config', 'mavros_pixhawk6c.yaml')
    default_nav2_params = os.path.join(nav_share, 'config', 'nav2_params.yaml')
    default_rviz = os.path.join(nav_share, 'rviz', 'usv_nav2.rviz')

    fcu_url = LaunchConfiguration('fcu_url')
    gcs_url = LaunchConfiguration('gcs_url')
    use_sim_time = LaunchConfiguration('use_sim_time')
    enable_nav2 = LaunchConfiguration('enable_nav2')
    enable_mission = LaunchConfiguration('enable_mission')
    controller_mode = LaunchConfiguration('controller_mode')
    enable_camera_bridge = LaunchConfiguration('enable_camera_bridge')
    pan_serial_port = LaunchConfiguration('pan_serial_port')
    auto_guided = LaunchConfiguration('auto_guided')
    auto_arm = LaunchConfiguration('auto_arm')
    relay_odom = LaunchConfiguration('relay_odom')
    relay_imu = LaunchConfiguration('relay_imu')
    publish_stamped_fallback = LaunchConfiguration('publish_stamped_fallback')
    rviz = LaunchConfiguration('rviz')
    mavros_params_file = LaunchConfiguration('mavros_params_file')
    params_file = LaunchConfiguration('params_file')

    nav2_mppi_cond = PythonExpression([
        "'", enable_nav2, "'.lower() == 'true' and '", controller_mode, "' == 'mppi'",
    ])
    nav2_ilos_cond = PythonExpression([
        "'", enable_nav2, "'.lower() == 'true' and '", controller_mode, "' == 'ilos_mrpp'",
    ])
    use_ilos_mrpp = PythonExpression(["'", controller_mode, "' == 'ilos_mrpp'"])

    lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'fcu_url',
            default_value='/dev/ttyACM0:921600',
            description=(
                'Pixhawk 6C MAVLink FCU URL '
                '(/dev/ttyACM0:921600 via WSL2 usbipd-win, or /dev/ttyAMA0:921600 on Pi 5 TELEM2).'
            ),
        ),
        DeclareLaunchArgument(
            'gcs_url',
            default_value='',
            description='Optional GCS MAVLink bridge URL for QGroundControl (e.g. udp://@127.0.0.1:14550).',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use hardware system clock (false on real USV / Pixhawk 6C bench).',
        ),
        DeclareLaunchArgument(
            'enable_nav2',
            default_value='true',
            description='Launch Nav2 core stack (SmacPlannerHybrid + BT Navigator + controller).',
        ),
        DeclareLaunchArgument(
            'enable_mission',
            default_value='true',
            description='Launch autonomous mission_manager (C* + IACO Stage 1/2 + 360 scan).',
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
            description='Launch camera_pan_bridge (Feetech ST3215 pan servo + 15s PointCloud2 bridge).',
        ),
        DeclareLaunchArgument(
            'pan_serial_port',
            default_value='/dev/ttyUSB0',
            description='Serial port for Feetech ST3215 pan servo bus (auto dry-run if absent).',
        ),
        DeclareLaunchArgument(
            'auto_guided',
            default_value='false',
            description='Request ArduRover GUIDED mode once after 1s setpoint pre-stream (safe default: false).',
        ),
        DeclareLaunchArgument(
            'auto_arm',
            default_value='false',
            description='Request Pixhawk 6C ARM once after entering GUIDED (safe default: false).',
        ),
        DeclareLaunchArgument(
            'relay_odom',
            default_value='true',
            description='Relay /mavros/local_position/odom (SensorDataQoS) to /odom (Reliable QoS).',
        ),
        DeclareLaunchArgument(
            'relay_imu',
            default_value='true',
            description='Relay /mavros/imu/data (SensorDataQoS) to /usv/imu/data (Reliable QoS).',
        ),
        DeclareLaunchArgument(
            'publish_stamped_fallback',
            default_value='false',
            description='Also publish TwistStamped to /mavros/setpoint_velocity/cmd_vel alongside unstamped.',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Launch RViz2 visualization (default false on headless Raspberry Pi 5).',
        ),
        DeclareLaunchArgument(
            'mavros_params_file',
            default_value=default_mavros_params,
            description='Full path to MAVROS2 Pixhawk 6C YAML configuration file.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_nav2_params,
            description='Full path to Nav2 parameters YAML file.',
        ),

        # AMD Radeon iGPU hint on WSLg when rviz:=true
        SetEnvironmentVariable(name='MESA_D3D12_DEFAULT_ADAPTER_NAME', value='AMD'),

        # Propagate use_sim_time globally (including Nav2 internal local_costmap & global_costmap)
        SetParameter(name='use_sim_time', value=use_sim_time),

        # 1. MAVROS 2 Node (Pixhawk 6C NavEKF3 Tier 1 + Skid-Steer Tier 5 via MAVLink2)
        Node(
            package='mavros',
            executable='mavros_node',
            output='screen',
            parameters=[
                mavros_params_file,
                {
                    'fcu_url': fcu_url,
                    'gcs_url': gcs_url,
                    'tgt_system': 1,
                    'tgt_component': 1,
                    'fcu_protocol': 'v2.0',
                    'use_sim_time': use_sim_time,
                },
            ],
        ),

        # 2. Static TF: map -> odom (local ENU mission origin datum)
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

        # 3. Static TF: base_link -> camera_link (0.14 m forward bow mount, 0.163 m above base_link)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_camera_broadcaster',
            output='screen',
            arguments=[
                '--x', '0.14', '--y', '0.0', '--z', '0.163',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'base_link',
                '--child-frame-id', 'camera_link',
            ],
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        # 4. USV Pixhawk 6C Safety Velocity & Telemetry Relay Bridge (20 Hz setpoint stream)
        Node(
            package='usv_navigation',
            executable='pixhawk_mavlink_bridge',
            name='pixhawk_mavlink_bridge',
            output='screen',
            parameters=[
                mavros_params_file,
                {
                    'use_sim_time': use_sim_time,
                    'auto_guided': auto_guided,
                    'auto_arm': auto_arm,
                    'relay_odom': relay_odom,
                    'relay_imu': relay_imu,
                    'publish_stamped_fallback': publish_stamped_fallback,
                },
            ],
        ),

        # 5. Real Hardware Camera Pan Servo ST3215 + 15s AI Perception PointCloud2 Bridge
        Node(
            package='usv_navigation',
            executable='camera_pan_bridge',
            name='camera_pan_bridge',
            output='screen',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'serial_port': pan_serial_port,
                    'pan_serial_port': pan_serial_port,
                },
            ],
            condition=IfCondition(enable_camera_bridge),
        ),

        # 6. Nav2 Core Stack (MPPIController or remapped idle when guidance_node owns /cmd_vel)
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            condition=IfCondition(nav2_mppi_cond),
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            remappings=[('cmd_vel', '/cmd_vel_mppi_unused')],
            condition=IfCondition(nav2_ilos_cond),
        ),
        Node(
            package='usv_navigation',
            executable='guidance_node',
            name='guidance_node',
            output='screen',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'enabled': True,
                    'cmd_vel_topic': '/cmd_vel',
                },
            ],
            condition=IfCondition(use_ilos_mrpp),
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            condition=IfCondition(enable_nav2),
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            condition=IfCondition(enable_nav2),
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            condition=IfCondition(enable_nav2),
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                {'autostart': True},
                {'node_names': lifecycle_nodes},
            ],
            condition=IfCondition(enable_nav2),
        ),

        # 7. Autonomous USV Mission Manager (C* Coverage + IACO Stage 1/2 + 360 Scan)
        Node(
            package='usv_navigation',
            executable='mission_manager',
            name='mission_manager',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(enable_mission),
        ),

        # 8. Optional RViz2 Visualization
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
