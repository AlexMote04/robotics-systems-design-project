# Architecture

How the software is split up, where each piece runs, and how the pieces talk.
Read alongside `data-flow.html` (the picture) and `development-plan.md` (the order we build it in).

> **Status: provisional.** The overall topology holds: which computers there are, what runs where,
> the NUC doing the heavy work, and `mission` talking to each subsystem through one interface.
> The details (node names, topic names, message types) are proposals. Each subsystem owner settles
> them on their own branch, and this file is updated once they are agreed.

## 0. Subsystems and owners

| Subsystem | Owner | Nodes in this file | What it hands to the rest of the system |
|---|---|---|---|
| Perception: colour and object detection, getting coordinates | `Tosam` | `colour_detector`, `object_locator` | Each object's (and bin's) colour and position in `map` |
| Manipulator: grabbing objects from their coordinates | `Haoming` | `real_point_arm`, `arm_controller` | Pick / place / stow from a target position, with success or failure |
| Lidar SLAM, Navigation | `Yutong` | `rplidar_node`, `slam_toolbox`, Nav2, `lidar_processor`, `frontier_explorer`, `frontier_goal_selector`, `exploration_manager`, `nav2_goal_client` | `/map`, the `map → odom` transform, frontier exploration and goal-based navigation |
| Mission, robot model, simulation, integration | `<not yet assigned>` | `mission`, `robot_state_publisher` (ours) | Holds the system together |

Each owner works on their own branch off `main` and adds their packages under `src/`. Where two
subsystems meet (the tables in section 2), both owners agree the interface before merging.

## 1. Nodes and where they run

A **node** is one running program in ROS 2. Nodes on different computers talk over the
network as if they were on the same machine, so *where* a node runs is a choice about
CPU load, cables and Wi-Fi traffic, not about how the code is written.

| Node | Computer | Ours or existing | Job |
|---|---|---|---|
| LeoOS base stack: `firmware`, `firmware_message_converter`, `leo_system`, `imu_filter`, `odom_filter`, `robot_state_publisher` | Rover Pi | Existing (LeoOS) | Turns `/cmd_vel` into wheel speeds; publishes `/merged_odom` (wheels + IMU), the `odom → base_footprint` transform, IMU and battery |
| Leo built-in camera: `camera/debayer`, `camera/rectify_*`, `image_container`, `web_video_server` | Rover Pi | Existing (LeoOS) | **To turn off.** We use the D435; these cost Pi CPU and Wi-Fi |
| `real_point_arm` | Arm Pi | Teammate's (uses `pymycobot`) | Runs the whole grasp sequence on the real arm from one message. See "Arm: real vs sim" below |
| `rplidar_node` | NUC | Existing (`rplidar_ros`) | Publishes `/scan` |
| `realsense2_camera_node` | NUC | Existing (`realsense2_camera`) | Publishes colour and depth images (depth at 848×480) |
| `robot_state_publisher` | NUC | Existing | Publishes the fixed mount positions (lidar, camera, arm) and the arm's link positions into TF |
| `slam_toolbox` | NUC | Existing | Builds the map; corrects the robot's position on it |
| Nav2 | NUC | Existing (we configure it) | Plans and drives paths; depth-camera obstacle layer for what the lidar misses |
| `lidar_processor` | NUC | Ours | Monitors LiDAR scan data |
| `frontier_explorer` | NUC | Ours | Detects and visualises frontiers in the occupancy grid |
| `frontier_goal_selector` | NUC | Ours | Selects candidate exploration goals from the map |
| `exploration_manager` | NUC | Ours | Manages exploration goals and states; currently uses simulated navigation outcomes |
| `nav2_goal_client` | NUC | Ours | Validates exploration goals and interfaces with the Nav2 action server; dry-run by default |
| `colour_detector` | NUC | Ours | Finds coloured blobs in the colour image |
| `object_locator` | NUC | Ours | Blob + depth → 3D point on the map; size check; stores bin positions |
| `arm_controller` | NUC (real) / laptop (sim) | Ours | Gives `mission` one pick/place interface. Real robot: converts the target into arm-base coordinates and forwards it to `real_point_arm`. Sim: our own grasp sequence (the learning version) |
| `mission` | NUC | Ours | State machine: search → approach → pick → return → place → repeat |
| RViz, rqt, start/stop | Laptop | Existing | Watching and debugging only. The robot keeps going if the laptop drops out |

### Why it's split this way

- **Everything heavy runs on the NUC.** The camera and lidar are plugged into it by USB, so
  their data never crosses the network. Only small messages travel between the NUC and the
  rover Pi: `/cmd_vel` one way; odometry, IMU and TF the other.
- **NUC ↔ arm Pi is Ethernet; NUC ↔ rover Pi is Wi-Fi for now.** The NUC has one Ethernet port,
  which currently goes to the arm Pi. Once we have an Ethernet switch, the NUC, arm Pi and rover
  Pi all plug into it and the rover link moves to a cable as well: no dropouts, and the NUC no
  longer has to join the rover's Wi-Fi. Until then, the rover link runs over the rover's Wi-Fi.
  Nothing in the software changes between the two: ROS 2 finds nodes the same way over either.
  See `../network.md`.
- **Both Pis stay as plain drivers.** The rover Pi also runs the Wi-Fi hotspot, so anything
  heavy there slows the whole network. The arm Pi gets angles and sends angles back; all the
  arm *thinking* (where to go, in what order) lives in `arm_controller` on the NUC, where it
  can use TF and is easy to debug.
- **Arm topics go under `/arm`.** The rover already publishes `/joint_states` (for its
  wheels), so an un-namespaced arm would clash with it.
- **In simulation, only the two Pi rows change.** Gazebo stands in for the rover Pi and the
  arm Pi, and every NUC node runs unchanged on a laptop. That's what makes the sim worth
  building: the code we test there is the code that runs on the robot.

### What's already on the robot (checked 2026-11-18)

Raw outputs are in `../robot-snapshots/`.

**Rover TF tree** (`frames_2026-11-18_17.18.34.pdf`):

```
odom ──► base_footprint ──► base_link ──┬─► rocker_L_link ──► wheel_FL_link, wheel_RL_link
 (odom_filter, 100 Hz)      (fixed)     ├─► rocker_R_link ──► wheel_FR_link, wheel_RR_link
                                        ├─► camera_frame ──► camera_optical_frame   (Leo's own camera)
                                        ├─► imu_frame
                                        └─► antenna_link
```

- `base_footprint` (on the floor, under the rover's centre) is the robot's root frame. Nav2
  will use it as the robot frame and `/merged_odom` as odometry.
- Missing, and ours to add: `map → odom` (slam_toolbox), and the lidar, D435 and arm frames
  hanging off `base_link`.
- `camera_frame` is the Leo's built-in camera. We'll name the D435 `d435` so its frames
  (`d435_link`, `d435_color_optical_frame`, …) can't be confused with it.
- The rover Pi already runs a `robot_state_publisher` for the rover's URDF. **Decision:** leave it
  alone, and run a second one on the NUC that publishes only our additions (lidar, D435, arm),
  starting from `base_link`. TF happily accepts different parts of the tree from different
  publishers, so LeoOS stays untouched.
- `frames_2026-11-04_12.44.29.gv` is from the simulator (its timestamps are ~319 s of sim time,
  not real time). It has the same tree, but `odom` is published at 20 Hz instead of 100 Hz.

### Arm: real vs sim

**Real arm** (teammate's `real_point_arm`, on the arm Pi). One message with
`[X, Y, Z, RX, RY, RZ]` (mm and degrees, in the arm's own base coordinates) triggers:

1. Move to that pose, above the object (`send_coords`).
2. Open the gripper if it isn't already.
3. Record the actual pose, then move 50 mm straight down, keeping the same orientation.
4. Close the gripper.
5. Return to the recorded pose with the gripper closed.

The current prototype logs position errors and carries on with the sequence; whether the
object was picked up is only checked by eye (see question 3 below).

This is our top-down grasp. So the caller has to send a pose **50 mm above the grasp
height**, gripper pointing down, with `RZ` matching the object's yaw.

**Sim arm.** We write our own version of the same sequence (inverse kinematics, then joint
commands to Gazebo), purely as a learning exercise.

**The rule that keeps them interchangeable:** `mission` never talks to either arm directly.
It only talks to `arm_controller`, which offers the same interface in both cases ("pick the
object at point P in the `map` frame", "place over point Q", "stow", each reporting success or
failure). Swapping the real arm for the sim arm only changes what `arm_controller` does inside.

**Still to agree with the manipulator owner:**

| # | Question | Why it matters |
|---|---|---|
| 1 | Exact topic and message type: is it `/arm_real/grasp_here`? (The topic list has no `move_and_grasp`.) `ros2 topic info -v` shows the type | `arm_controller` has to publish exactly that |
| 2 | What does `/arm_real/result` contain, and when is it sent? | `mission` must know when a grasp has finished and whether it worked, or it can't move on or retry |
| 3 | Can the result report success? After closing, `get_gripper_value()` should read about 30 mm if it's holding the object and about 0 if it closed on nothing | Replaces checking visually, which won't work during an autonomous run |
| 4 | Does the 50 mm descent move in a straight line? (`send_coords` mode 1 is linear, mode 0 isn't) | A curved descent can knock the object, and pushing isn't allowed (C15) |
| 5 | Commands for releasing over a bin, and a stow pose for driving (inside the footprint, out of the camera's view) | Needed for Place and for driving safely |
| 6 | Where exactly is the arm's base origin and which way do its X/Y axes point, relative to the rover? | We need the fixed `base_link → arm base` transform to convert camera points into arm coordinates |
| 7 | Could it publish the joint angles (`get_angles()`) as `/arm/joint_states` a few times a second? | Nice to have: shows the arm in RViz. Not essential if the arm is always stowed while driving |

## 2. Messages between nodes

The names and types below are proposals. The ones that cross a subsystem boundary
(`/objects`, `/bins`, `/arm_command`, `/map`) are what the owners on each side need to agree.

Three ways for nodes to talk, and when we use each:

- **Topic:** a stream with no reply (sensor data, "here's what I can see now").
- **Service:** a request with a quick reply (start the mission → "OK, started").
- **Action:** a long job that reports progress and a final result, and **can be cancelled**
  (drive somewhere, pick an object). Cancelling is how the stop command interrupts things.

```
 D435 ──image──► colour_detector ──/detections──► object_locator ──/objects, /bins──► mission
 D435 ──depth──────────────────────────────────────►    ▲                              │  │
                                                        TF                             │  │
         laptop ──/mission/start, /mission/stop (services)──────────────────────────► │  │
         laptop ◄──/mission/state───────────────────────────────────────────────────── │  │
                                         Nav2 ◄──navigate_to_pose (action)──────────────┘  │
           real_point_arm ◄──/arm_real/*── arm_controller ◄──/arm_command (action)─────────┘
```

| Name | Type | From → to | Kind | Contents |
|---|---|---|---|---|
| `/detections` | `vision_msgs/Detection2DArray` | colour_detector → object_locator | Topic | Each blob: colour (as `class_id`), pixel box, pixel count. Header frame is the D435 colour optical frame |
| `/objects` | `vision_msgs/Detection3DArray` | object_locator → mission | Topic | Every object seen so far: colour, position and yaw in `map`, size. Averaged over sightings |
| `/bins` | `vision_msgs/Detection3DArray` | object_locator → mission | Topic | The three bins: colour and position in `map`, stored at mission start |
| `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | mission or nav2_goal_client → Nav2 | Action | Goal pose in `map`; navigation feedback and final result |
| `/arm_command` | `team5_interfaces/action/ArmCommand` (ours) | mission → arm_controller | Action | Command (PICK, PLACE or STOW) + target pose in `map`; result success + reason |
| `/arm_real/*` | TBC with teammate | arm_controller → real_point_arm | Topics | Pose in arm-base mm/degrees; result |
| `/mission/start`, `/mission/stop` | `std_srvs/srv/Trigger` | laptop → mission | Services | Empty request; reply confirms it arrived |
| `/mission/state` | `std_msgs/msg/String` | mission → laptop | Topic | Current state, e.g. `SEARCH`, `PICK green`. For watching and for verification logs |
| `/exploration/goal_candidate` | `geometry_msgs/msg/PoseStamped` | frontier_goal_selector → exploration_manager | Topic | Candidate exploration goal in `map` |
| `/exploration/selected_goal` | `geometry_msgs/msg/PoseStamped` | exploration_manager → nav2_goal_client | Topic | Approved exploration goal |
| `/exploration/status` | `std_msgs/msg/String` | exploration_manager → monitoring / future mission | Topic | Exploration state |
| `/exploration/blocked_goals` | `std_msgs/msg/String` | exploration_manager → frontier_goal_selector | Topic | JSON-encoded completed and failed locations |
| `/navigation/goal_status` | `std_msgs/msg/String` | nav2_goal_client → monitoring / future mission | Topic | Navigation goal status |
| `/exploration/pause` | `std_srvs/srv/Trigger` | Future mission → exploration_manager | Service | Pause exploration goal dispatch |
| `/exploration/resume` | `std_srvs/srv/Trigger` | Future mission → exploration_manager | Service | Resume exploration |
| `/exploration/reset` | `std_srvs/srv/Trigger` | Future mission → exploration_manager | Service | Reset exploration history |
| `/navigation/cancel_goal` | `std_srvs/srv/Trigger` | Future mission → nav2_goal_client | Service | Request cancellation of an accepted exploration goal |

### Why these choices

- **Standard message types wherever one fits.** `vision_msgs` already describes "a thing
  of class X at this box / pose", so we don't invent our own. Only `ArmCommand` is custom,
  because no standard action means "pick at this pose". Custom types need their own small
  package (`team5_interfaces`).
- **Positions travel in the `map` frame.** The mission and Nav2 both think in `map`.
  `object_locator` does the camera → map conversion once, via TF, and `arm_controller` does
  map → arm-base once. Nobody else does frame maths.
- **`object_locator` remembers objects; `mission` remembers what's done.** Perception
  averages repeated sightings into one steady position per object. The mission only decides
  which object is next and marks it collected.
- **Stop works at three levels.** `/mission/stop` cancels the Nav2 and arm actions and
  stops the wheels. If the software itself has hung, the rover stops by itself when
  `/cmd_vel` stops arriving for 0.5 s. The physical e-stop / power switch is the last
  resort (C17).
- **Start and stop are services, not topics.** The laptop sends them over Wi-Fi, so we want
  proof that the command arrived. A service reply gives that; a topic message can silently get lost.

### Still to decide (later tasks)

- The camera-guided final approach (task 6c): part of `mission`, or its own node.
- Frontier-based exploration has been implemented as a prototype, including frontier detection, goal selection, exploration management and a Nav2 action client.
- The exploration manager currently simulates navigation outcomes. Integration with actual Nav2 action results remains ongoing.
- Mission and exploration must coordinate navigation control to prevent conflicting goals.
- Pausing exploration does not automatically cancel an active Nav2 goal. Cancellation and confirmation of goal termination are required before transferring navigation control.
- The final odometry topic (`/odom` or `/merged_odom`) and robot base frame configuration remain to be confirmed on the real robot.
- Depth-camera obstacle layer integration and full real-robot navigation testing remain ongoing.


## Implemented arm interface for the hardware bench

The current `leo_manipulation` package runs `point_arm.py --move-only` on the myCobot Pi. The NUC sends pose commands over Ethernet. The Pi runs the motion and gripper sequence through the local `pymycobot` serial connection. The mission interface described above is provisional.

- `/arm_real/move_and_grasp` takes a pre-grasp pose above the block. The Pi approaches, descends 50 mm, closes the gripper, lifts, and returns upright with the gripper closed.
- `/arm_real/move_and_place` takes a release pose. The Pi approaches, opens the gripper after stopping, and returns upright with the gripper open.
- Both commands use `std_msgs/msg/Float64MultiArray` with `[X_mm, Y_mm, Z_mm, RX_deg, RY_deg, RZ_deg]` in the SDK base frame. Completion is reported on `/arm_real/result` as JSON in `std_msgs/msg/String`. `holding_unverified` requires visual confirmation.

See the [manipulator runbook](../../src/leo_manipulation/README.md) for startup and the remaining bench topics.
