from pathlib import Path
import json
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    root=Path(get_package_share_directory('leo_arm_gazebo'))
    robot=(root/'arm.urdf').read_text().replace('package://leo_arm_gazebo/',str(root)+'/')
    joints=json.loads((root/'joints.json').read_text())
    return LaunchDescription([
        DeclareLaunchArgument('gui',default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory('ros_gz_sim'))/'launch/gz_sim.launch.py')),launch_arguments={'gz_args':'-r -s "'+str(root/'world.sdf')+'"'}.items()),
        Node(package='ros_gz_sim',executable='create',arguments=['-world','arm_lab','-string',robot,'-name','arm_lab'],output='screen'),
        Node(package='robot_state_publisher',executable='robot_state_publisher',name='arm_sim_state_publisher',parameters=[{'use_sim_time':True,'robot_description':robot}],remappings=[('joint_states','/arm_sim/joint_states')]),
        Node(package='ros_gz_bridge',executable='parameter_bridge',arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/arm_sim/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ]+['/arm_sim/'+j+'/target@std_msgs/msg/Float64]gz.msgs.Double' for j in joints],output='screen'),
        TimerAction(period=3.0,actions=[ExecuteProcess(cmd=['gz','sim','-g'],condition=IfCondition(LaunchConfiguration('gui')))])
    ])
