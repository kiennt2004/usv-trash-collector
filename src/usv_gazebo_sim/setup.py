import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'usv_gazebo_sim'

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
        (os.path.join('share', package_name, 'worlds'),
            glob(os.path.join('worlds', '*.sdf'))),
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nguyễn Trung Kiên',
    maintainer_email='kien@todo.todo',
    description='Mô phỏng vật lý mặt nước kênh rạch cho tàu USV tự hành vớt rác trên Gazebo Harmonic.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'thruster_mixer = usv_gazebo_sim.thruster_mixer:main',
        ],
    },
)
