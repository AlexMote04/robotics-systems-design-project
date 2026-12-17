import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'leo_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yutong Ge',
    maintainer_email='307172706@qq.com',
    description='TODO: LiDAR-based SLAM, autonomous exploration and Nav2 navigation for Team 5 Leo Rover.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lidar_processor = leo_navigation.lidar_processor:main',
            'fake_lidar = leo_navigation.fake_lidar:main',
            'frontier_explorer = leo_navigation.frontier_explorer:main',
            'fake_map = leo_navigation.fake_map:main',
            'frontier_goal_selector = leo_navigation.frontier_goal_selector:main',
            'nav2_goal_client = leo_navigation.nav2_goal_client:main',
            'fake_robot_tf = leo_navigation.fake_robot_tf:main',
            'exploration_manager = leo_navigation.exploration_manager:main',
        ],
    },
)
