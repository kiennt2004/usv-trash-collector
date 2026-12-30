import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'usv_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml'))
            + glob(os.path.join('config', '*.xml'))
            + glob(os.path.join('config', '*.parm'))),
        (os.path.join('share', package_name, 'rviz'),
            glob(os.path.join('rviz', '*.rviz'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nguyễn Trung Kiên',
    maintainer_email='kien@todo.todo',
    description='Gói điều hướng tự hành USV trên kênh rạch dùng SmacPlannerHybrid + MPPIController.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sim_camera_perception = usv_navigation.sim_camera_perception_node:main',
            'mission_manager = usv_navigation.mission_manager_node:main',
            'stm32_mavlink_bridge = usv_navigation.stm32_mavlink_bridge_node:main',
            'camera_pan_bridge = usv_navigation.camera_pan_bridge_node:main',
            'guidance_node = usv_navigation.guidance_node:main',
            'reverse_gate = usv_navigation.reverse_gate:main',
            'gps_nmea_node = usv_navigation.gps_nmea_node:main',
            'gps_web_map = usv_navigation.gps_web_map_node:main',
            'trip_logger = usv_navigation.trip_logger_node:main',
        ],
    },
)
