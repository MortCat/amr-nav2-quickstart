from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'amr_nav2_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.rviz') + glob('config/*.urdf'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='From-scratch AMR Nav2 bringup with EKF + SLAM/AMCL, topics defined via YAML.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'goal_bridge = amr_nav2_bringup.nodes.adapters.goal_bridge:main',
            'cmd_vel_to_diff_wheel = amr_nav2_bringup.nodes.adapters.cmd_vel_to_diff_wheel:main',
            'odom_child_frame_fix = amr_nav2_bringup.nodes.adapters.odom_child_frame_fix:main',
            'lifecycle_activator = amr_nav2_bringup.nodes.orchestration.lifecycle_activator:main',
            'slam_toolbox_activator = amr_nav2_bringup.nodes.orchestration.lifecycle_activator:main',
            'nav2_activator = amr_nav2_bringup.nodes.orchestration.lifecycle_activator:main',
            'robot_description_publisher = amr_nav2_bringup.nodes.visualization.robot_description_publisher:main',
        ],
    },
)
