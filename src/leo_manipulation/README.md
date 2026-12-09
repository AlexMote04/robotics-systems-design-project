# myCobot manipulation

The NUC publishes ROS 2 commands over Ethernet. The myCobot 280 Pi runs
`point_arm.py`, which opens `/dev/ttyAMA0` at 1000000 baud using the
vendor's `pymycobot` SDK. Install or make that SDK available to the
Python interpreter on the Pi. Keep a single process in charge of that serial port.

## Start the controller on the Pi

Use the ROS discovery settings agreed with the NUC. Set these in each
terminal before starting the node or publishing. The bench setup used
`ROS_DOMAIN_ID=5` and `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`.
For the hardware demo, run the script from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
python3 src/leo_manipulation/leo_manipulation/point_arm.py --move-only
```

If this package is built on the Pi with
`colcon build --symlink-install --packages-select leo_manipulation` and
`install/setup.bash` has been sourced, the equivalent command is
`ros2 run leo_manipulation point_arm --move-only`.

## Send commands from the NUC or a test laptop

| Topic | Type | Meaning |
| --- | --- | --- |
| `/arm_real/move` | `geometry_msgs/msg/PointStamped` | XYZ in metres, `frame_id: arm_sdk`, keep current orientation |
| `/arm_real/move_pose` | `std_msgs/msg/Float64MultiArray` | Move to a full pose with the gripper unchanged |
| `/arm_real/grasp_here` | `std_msgs/msg/Empty` | Grasp from the current position |
| `/arm_real/move_and_grasp` | `std_msgs/msg/Float64MultiArray` | Approach a pose above the block, open if needed, descend 50 mm, close, lift, and return upright while holding |
| `/arm_real/move_and_place` | `std_msgs/msg/Float64MultiArray` | Move to the release pose, open after stopping, and return upright with the gripper open |
| `/arm_real/result` | `std_msgs/msg/String` | JSON result containing operation, status, state, and message |
| `/arm/stop` | `std_msgs/msg/Bool` | `true` requests a software stop |

Pose arrays are `[X_mm, Y_mm, Z_mm, RX_deg, RY_deg, RZ_deg]` in the SDK
base frame. The grasp command takes the pose **above** the block. The place
command takes the pose **at which to open the gripper**. Use values taught
on the current setup. The following are command templates:

```bash
ros2 topic pub --once /arm_real/move_and_grasp std_msgs/msg/Float64MultiArray '{data: [X_MM, Y_MM, Z_MM, RX_DEG, RY_DEG, RZ_DEG]}'
ros2 topic pub --once /arm_real/move_and_place std_msgs/msg/Float64MultiArray '{data: [X_MM, Y_MM, Z_MM, RX_DEG, RY_DEG, RZ_DEG]}'
```

Commands begin immediately. Check the path on the current setup and wait
for the result before sending another request. The grasp and place sequences
log pose errors and can continue after a move stops short. The actual
position and controller error are in the Pi terminal. A grasp result of
`holding_unverified` requires visual confirmation of the block.
The terminal also prints the final upright pose after grasp and place.
