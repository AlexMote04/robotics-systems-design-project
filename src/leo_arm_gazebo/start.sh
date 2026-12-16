#!/usr/bin/env bash
# Run the isolated Gazebo scene from a built colcon workspace.
set -e
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/setup.bash"
export ROS_DOMAIN_ID=55
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=leo_arm_lab
exec ros2 launch leo_arm_gazebo sim.launch.py "$@"
