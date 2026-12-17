# Gazebo coordinate pick and place

Use a fresh instance of the fixed workcell and no other arm command publisher.
From the repository root in all three terminals, run

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=85 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=leo_coordinate_demo
```

Terminal 1: `ros2 launch leo_arm_gazebo sim.launch.py`

Terminal 2: `ros2 run leo_arm_gazebo coordinate_arm`

Terminal 3, first request (default scene):

```bash
ros2 topic pub --once /arm_sim/pick geometry_msgs/msg/PointStamped "{header: {frame_id: g_base}, point: {x: 0.22, y: 0.0, z: 0.065}}"
```

Wait for `ok: true` and `state: holding` in terminal 2. The arm keeps
the grasp and waits. Then send the second request:

```bash
ros2 topic pub --once /arm_sim/place geometry_msgs/msg/PointStamped "{header: {frame_id: g_base}, point: {x: 0.0, y: 0.23, z: 0.03}}"
```

Look for `ok: true`, `state: idle`, and `Block placed`. Status is also
published as JSON in a ROS String on `/arm_sim/result`.

Both inputs are in metres, relative to `g_base` (0.35 m above the Gazebo
world origin in this scene). Pick expects the block centre; place expects
the centre of the bin opening. Inverse kinematics assumes a top-down
approach, and the fixture check tracks the Gazebo test object called
`red_block`; no colour matching is performed. The model, clearances and
verification tolerances are specific to this stationary test scene. This
does not perform general collision planning or accept goals in other
frames. A fault during motion stops the sequence; reset the world and
restart the node before trying again.

Validated on an isolated Gazebo instance after moving the test block
1 cm in +Y: `pick(0.22, 0.01, 0.065)` returned holding, then
`place(0.0, 0.23, 0.03)` returned idle after verifying the block settled in
the bin. Place while empty and an unreachable pick target were rejected.
