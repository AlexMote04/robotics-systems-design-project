import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    # Find our Navigation package
    leo_navigation_dir = get_package_share_directory(
        'leo_navigation'
    )

    # Find SLAM Toolbox
    slam_toolbox_dir = get_package_share_directory(
        'slam_toolbox'
    )

    # Our SLAM configuration file
    slam_params_file = os.path.join(
        leo_navigation_dir,
        'config',
        'slam_params.yaml'
    )

    # Official SLAM Toolbox launch file
    slam_launch_file = os.path.join(
        slam_toolbox_dir,
        'launch',
        'online_async_launch.py'
    )

    # Simulation time option
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                slam_launch_file
            ),
            launch_arguments={
                'slam_params_file': slam_params_file,
                'use_sim_time': use_sim_time
            }.items()
        )

    ])