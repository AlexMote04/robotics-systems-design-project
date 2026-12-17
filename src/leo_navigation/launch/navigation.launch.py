import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription
)
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    # Find installed package directories
    leo_navigation_dir = get_package_share_directory(
        'leo_navigation'
    )

    nav2_bringup_dir = get_package_share_directory(
        'nav2_bringup'
    )

    # Our Nav2 configuration file
    nav2_params_file = os.path.join(
        leo_navigation_dir,
        'config',
        'nav2_params.yaml'
    )

    # Official Nav2 navigation launch file
    nav2_launch_file = os.path.join(
        nav2_bringup_dir,
        'launch',
        'navigation_launch.py'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')

    return LaunchDescription([

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock'
        ),

        DeclareLaunchArgument(
            'autostart',
            default_value='false',
            description='Automatically activate Nav2 lifecycle nodes'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                nav2_launch_file
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'params_file': nav2_params_file,
                'use_composition': 'False',
            }.items()
        )

    ])