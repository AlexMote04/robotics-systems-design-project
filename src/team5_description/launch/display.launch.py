"""Show the robot model in RViz.

    ros2 launch team5_description display.launch.py
    ros2 launch team5_description display.launch.py include_leo:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    include_leo = LaunchConfiguration("include_leo")

    # Run xacro on our file; the output (plain URDF text) becomes a parameter.
    xacro_file = PathJoinSubstitution(
        [FindPackageShare("team5_description"), "urdf", "team5_robot.urdf.xacro"])
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " include_leo:=", include_leo]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument("include_leo", default_value="true"),

        # Reads the URDF, publishes the fixed frames on /tf_static and the moving ones
        # (wheels, later the arm) on /tf, using the angles it hears on /joint_states.
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),

        # Stands in for the real robot: publishes every movable joint at angle 0.
        Node(package="joint_state_publisher", executable="joint_state_publisher"),

        Node(package="rviz2", executable="rviz2"),
    ])
