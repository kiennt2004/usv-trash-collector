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
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _resolve_nav_share() -> str:
    if get_package_share_directory is not None:
        try:
            return get_package_share_directory('usv_navigation')
        except PackageNotFoundError:
            pass
    return str(Path(__file__).resolve().parent.parent)


def generate_launch_description() -> LaunchDescription:
    nav_share = _resolve_nav_share()
    default_ekf = os.path.join(nav_share, 'config', 'ekf_usv_stm32.yaml')
    default_nav2 = os.path.join(nav_share, 'config', 'nav2_params.yaml')

    stm32_port = LaunchConfiguration('stm32_port')
    stm32_baud = LaunchConfiguration('stm32_baud')
    force_dry_run = LaunchConfiguration('force_dry_run')
    enable_ekf = LaunchConfiguration('enable_ekf')
    enable_gps = LaunchConfiguration('enable_gps')
    enable_usb_gps = LaunchConfiguration('enable_usb_gps')
    gps_port = LaunchConfiguration('gps_port')
    gps_baud = LaunchConfiguration('gps_baud')
    gps_dry_run = LaunchConfiguration('gps_dry_run')
    enable_gps_map = LaunchConfiguration('enable_gps_map')
    gps_map_port = LaunchConfiguration('gps_map_port')
    enable_nav2 = LaunchConfiguration('enable_nav2')
    enable_mission = LaunchConfiguration('enable_mission')
    enable_camera_bridge = LaunchConfiguration('enable_camera_bridge')
    enable_trip_logger = LaunchConfiguration('enable_trip_logger')
    controller_mode = LaunchConfiguration('controller_mode')
    ekf_params_file = LaunchConfiguration('ekf_params_file')
    params_file = LaunchConfiguration('params_file')

    use_mppi = PythonExpression([
        "'", enable_nav2, "'.lower() == 'true' and '", controller_mode, "' == 'mppi'",
    ])
    use_ilos_nav2 = PythonExpression([
        "'", enable_nav2, "'.lower() == 'true' and '", controller_mode, "' == 'ilos_mrpp'",
    ])
    use_ilos = PythonExpression(["'", controller_mode, "' == 'ilos_mrpp'"])
    use_ekf_gps = PythonExpression([
        "'", enable_ekf, "'.lower() == 'true' and '", enable_gps, "'.lower() == 'true'",
    ])
    use_usb_gps = PythonExpression([
        "'", enable_usb_gps, "'.lower() == 'true' or '", gps_dry_run, "'.lower() == 'true'",
    ])

    lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
    ]

    return LaunchDescription([
        DeclareLaunchArgument('stm32_port', default_value='/dev/ttyAMA0'),
        DeclareLaunchArgument('stm32_baud', default_value='921600'),
        DeclareLaunchArgument('force_dry_run', default_value='false'),
        DeclareLaunchArgument('enable_ekf', default_value='true'),
        DeclareLaunchArgument('enable_gps', default_value='true'),
        DeclareLaunchArgument('enable_usb_gps', default_value='false'),
        DeclareLaunchArgument('gps_port', default_value='auto'),
        DeclareLaunchArgument('gps_baud', default_value='9600'),
        DeclareLaunchArgument('gps_dry_run', default_value='false'),
        DeclareLaunchArgument('enable_gps_map', default_value='true'),
        DeclareLaunchArgument('gps_map_port', default_value='8088'),
        DeclareLaunchArgument('enable_nav2', default_value='true'),
        DeclareLaunchArgument('enable_mission', default_value='true'),
        DeclareLaunchArgument('enable_camera_bridge', default_value='true'),
        DeclareLaunchArgument('enable_trip_logger', default_value='true'),
        DeclareLaunchArgument(
            'controller_mode',
            default_value='ilos_mrpp',
            choices=['mppi', 'ilos_mrpp'],
        ),
        DeclareLaunchArgument('ekf_params_file', default_value=default_ekf),
        DeclareLaunchArgument('params_file', default_value=default_nav2),

        # 1. Cầu nối MAVLink 2 xuống STM32F407G-DISC1 (Motor BTS7960 + IMU/La bàn + GPS USART3 + Relay)
        #    publish_mount_state=False vì MountPoseState do Waveshare Pan-Tilt HAT (PCA9685) trên Pi 5 phát.
        Node(
            package='usv_navigation',
            executable='stm32_mavlink_bridge',
            name='stm32_mavlink_bridge',
            output='screen',
            parameters=[{
                'port': stm32_port,
                'baud': stm32_baud,
                'force_dry_run': force_dry_run,
                'publish_mount_state': False,
            }],
        ),

        # 2. Static TF map -> odom (khung tọa độ cục bộ khi chưa bật GPS toàn cục)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom_broadcaster',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'map', '--child-frame-id', 'odom',
            ],
        ),

        # 3. Hợp nhất định vị EKF (robot_localization) -> /odom & TF odom -> base_link
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_params_file],
            remappings=[('odometry/filtered', '/odom')],
            condition=IfCondition(enable_ekf),
        ),
        # Dự phòng đọc GPS USB-TTL nối thẳng Pi 5 (mặc định TẮT vì GPS chính đi qua STM32 USART3 -> stm32_mavlink_bridge)
        Node(
            package='usv_navigation',
            executable='gps_nmea_node',
            name='gps_nmea_node',
            output='screen',
            parameters=[{
                'port': gps_port,
                'baud': gps_baud,
                'force_dry_run': gps_dry_run,
            }],
            condition=IfCondition(use_usb_gps),
        ),
        Node(
            package='usv_navigation',
            executable='gps_web_map',
            name='gps_web_map',
            output='screen',
            parameters=[{'port': gps_map_port}],
            condition=IfCondition(enable_gps_map),
        ),
        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform_node',
            output='screen',
            parameters=[ekf_params_file],
            remappings=[
                ('imu', '/usv/imu/data'),
                ('gps/fix', '/gps/fix'),
                ('odometry/filtered', '/odom'),
            ],
            condition=IfCondition(use_ekf_gps),
        ),

        # 4. Cầu nối tri nhận Camera AI + Điều khiển Waveshare Pan-Tilt HAT (PCA9685 @ I2C1 0x40)
        #    MG90S (CH0) xoay ngang ±85° (slew 90°/s); SG90 (CH1) khóa cứng +10°.
        Node(
            package='usv_navigation',
            executable='camera_pan_bridge',
            name='camera_pan_bridge',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': False,
                    'external_mount_driver': False,
                    'pan_driver_mode': 'pca9685',
                    'pca9685_bus': 1,
                    'pca9685_address': 0x40,
                    'pca9685_pan_channel': 0,
                    'pca9685_tilt_channel': 1,
                    'pca9685_tilt_fixed_deg': 10.0,
                    'max_pan_speed_rad_s': 1.5708,
                    'enable_ibvs': True,
                    'ibvs_kp_rad_s': 0.65,
                    'ibvs_kd_rad': 0.04,
                    'ibvs_deadband': 0.08,
                    'ibvs_max_slew_rad_s': 0.90,
                    'ibvs_target_timeout_sec': 1.00,
                    'min_trash_confidence': 0.40,
                    'max_stale_age_sec': 0.75,
                    'publish_camera_tf': True,
                    'auto_on_start': False,
                    'force_dry_run': force_dry_run,
                },
            ],
            condition=IfCondition(enable_camera_bridge),
        ),

        # 5. Nav2 Core Stack + Luật dẫn đường ILOS + MRPP (qua cổng lùi /cmd_vel_nav -> reverse_gate -> /cmd_vel)
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': False}],
            remappings=[('cmd_vel', '/cmd_vel_nav'), ('/cmd_vel', '/cmd_vel_nav')],
            condition=IfCondition(use_mppi),
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': False}],
            remappings=[('cmd_vel', '/cmd_vel_mppi_unused')],
            condition=IfCondition(use_ilos_nav2),
        ),
        Node(
            package='usv_navigation',
            executable='guidance_node',
            name='guidance_node',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': False,
                    'enabled': True,
                    'auto_on_start': False,
                    'cmd_vel_topic': '/cmd_vel_nav',
                    'trash_obs_timeout_sec': 0.75,
                },
            ],
            condition=IfCondition(use_ilos),
        ),
        Node(
            package='usv_navigation',
            executable='reverse_gate',
            name='reverse_gate',
            output='screen',
            parameters=[params_file, {'use_sim_time': False, 'auto_on_start': False}],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': False}],
            condition=IfCondition(enable_nav2),
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': False}],
            remappings=[('cmd_vel', '/cmd_vel_nav'), ('/cmd_vel', '/cmd_vel_nav')],
            condition=IfCondition(enable_nav2),
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': False,
                    'default_nav_to_pose_bt_xml': os.path.join(
                        nav_share, 'config', 'usv_nav_to_pose_bt.xml'
                    ),
                    'default_nav_through_poses_bt_xml': os.path.join(
                        nav_share, 'config', 'usv_nav_through_poses_bt.xml'
                    ),
                },
            ],
            condition=IfCondition(enable_nav2),
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[
                {'use_sim_time': False},
                {'autostart': True},
                {'bond_timeout': 15.0},
                {'node_names': lifecycle_nodes},
            ],
            condition=IfCondition(enable_nav2),
        ),

        # 6. Điều phối nhiệm vụ tự hành (C* Coverage + IACO 2 tầng + Quét 360°)
        Node(
            package='usv_navigation',
            executable='mission_manager',
            name='mission_manager',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': False,
                    'auto_on_start': False,
                    'stale_env_timeout_sec': 0.75,
                },
            ],
            condition=IfCondition(enable_mission),
        ),

        # 7. Trip Logger (ghi hành trình chạy thật vào ~/usv_data/trips/)
        Node(
            package='usv_navigation',
            executable='trip_logger',
            name='trip_logger',
            output='screen',
            parameters=[{'use_sim_time': False, 'trip_mode': 'real'}],
            condition=IfCondition(enable_trip_logger),
        ),
    ])
