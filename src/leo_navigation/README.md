# Leo Rover Navigation Subsystem

**Team:** Team 5<br>
**Subsystem:** LiDAR SLAM and Navigation<br>
**Maintainer:** Yutong Ge<br>
**ROS Distribution:** ROS 2 Jazzy<br>
**Development Branch:** `navigation`

## 1. Overview

The `leo_navigation` package provides LiDAR-based mapping, frontier detection, exploration goal selection and Nav2 integration for the Team 5 Leo Rover.

The subsystem is designed to support:

- RPLidar A2 sensor monitoring.
- Real-time mapping using SLAM Toolbox.
- Frontier detection and visualisation.
- Autonomous exploration goal selection.
- Exploration state management.
- Goal-based navigation using Nav2.
- Integration with the mission and perception subsystems.

The package is currently under development. Offline exploration management and the Nav2 action client have been implemented, while closed-loop autonomous exploration and full mission integration remain ongoing.

## 2. Package Structure

```text
leo_navigation/
├── config/
│   ├── nav2_params.yaml
│   └── slam_params.yaml
├── launch/
│   ├── mapping.launch.py
│   └── navigation.launch.py
├── leo_navigation/
│   ├── __init__.py
│   ├── lidar_processor.py
│   ├── frontier_explorer.py
│   ├── frontier_goal_selector.py
│   ├── exploration_manager.py
│   ├── nav2_goal_client.py
│   ├── fake_lidar.py
│   ├── fake_map.py
│   └── fake_robot_tf.py
├── resource/
├── test/
├── LICENSE
├── package.xml
├── setup.cfg
├── setup.py
└── README.md
```

## 3. Node Responsibilities

| Node | Description |
|---|---|
| `lidar_processor` | Receives and monitors LiDAR scan data. |
| `frontier_explorer` | Detects frontiers in the occupancy grid and publishes visualisation markers. |
| `frontier_goal_selector` | Selects candidate exploration goals from the map while considering previously blocked locations. |
| `exploration_manager` | Manages candidate goals, exploration states and simulated navigation outcomes. |
| `nav2_goal_client` | Validates selected goals and optionally sends them to the Nav2 NavigateToPose action server. |
| `fake_lidar` | Generates simulated LiDAR data for offline testing. |
| `fake_map` | Generates a simulated occupancy grid for offline testing. |
| `fake_robot_tf` | Provides simulated robot transforms for offline testing. |

## 4. Dependencies and Build

The package requires ROS 2 Jazzy, SLAM Toolbox, Navigation2 and the ROS 2 dependencies declared in `package.xml`.

From the root of the team repository:

```bash
source /opt/ros/jazzy/setup.bash
source ~/leosim_ws/install/setup.bash
```

The Leo simulation workspace is required for the team's simulation environment.

Install the navigation package dependencies:

```bash
rosdep install --from-paths src/leo_navigation \
  --ignore-src --rosdistro jazzy -r -y
```

Build the workspace:

```bash
colcon build --symlink-install
source install/setup.bash
```

To build only the navigation package:

```bash
colcon build --symlink-install \
  --packages-select leo_navigation
```

Verify the installed executables:

```bash
ros2 pkg executables leo_navigation
```

## 5. Running SLAM

Before starting SLAM Toolbox, ensure that the LiDAR driver, robot odometry and required TF transforms are available.

For the real robot:

```bash
ros2 launch leo_navigation mapping.launch.py \
  use_sim_time:=false
```

For simulation:

```bash
ros2 launch leo_navigation mapping.launch.py \
  use_sim_time:=true
```

SLAM Toolbox provides the occupancy grid on `/map` and the `map → odom` transform.

## 6. Running Nav2

For the real robot:

```bash
ros2 launch leo_navigation navigation.launch.py \
  use_sim_time:=false autostart:=false
```

For simulation:

```bash
ros2 launch leo_navigation navigation.launch.py \
  use_sim_time:=true autostart:=false
```

Nav2 lifecycle nodes must be activated before navigation goals can be executed.

Before enabling motion, verify the robot footprint, TF tree, odometry, costmaps and velocity command interface.

## 7. Offline Exploration Testing

The exploration pipeline can be tested without commanding robot motion.

Run the following commands in separate terminals after sourcing the workspace.

When testing without a real map or robot TF, start the relevant mock nodes:

```bash
ros2 run leo_navigation fake_map
```

```bash
ros2 run leo_navigation fake_robot_tf
```

Do not run mock publishers alongside real publishers for the same data or transforms.

Start frontier visualisation:

```bash
ros2 run leo_navigation frontier_explorer
```

Start exploration goal selection:

```bash
ros2 run leo_navigation frontier_goal_selector
```

Start the exploration manager:

```bash
ros2 run leo_navigation exploration_manager
```

Start the Nav2 goal client in dry-run mode:

```bash
ros2 run leo_navigation nav2_goal_client
```

The `enable_navigation` parameter is disabled by default. In dry-run mode, the goal client validates and previews selected goals without sending navigation actions.

The exploration manager currently simulates navigation outcomes. Its default simulated goal duration is three seconds.

## 8. ROS 2 Interfaces

### Topics

| Topic | Message Type | Description |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR measurements. |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Occupancy grid map. |
| `/frontier_markers` | `visualization_msgs/msg/Marker` | Frontier visualisation. |
| `/exploration/goal_marker` | `visualization_msgs/msg/Marker` | Candidate goal visualisation. |
| `/exploration/goal_candidate` | `geometry_msgs/msg/PoseStamped` | Proposed exploration goal. |
| `/exploration/selected_goal` | `geometry_msgs/msg/PoseStamped` | Approved exploration goal. |
| `/exploration/status` | `std_msgs/msg/String` | Exploration manager state. |
| `/exploration/blocked_goals` | `std_msgs/msg/String` | JSON-encoded completed and failed exploration locations. |
| `/navigation/goal_status` | `std_msgs/msg/String` | Navigation goal client status. |

### Services

| Service | Type | Description |
|---|---|---|
| `/exploration/pause` | `std_srvs/srv/Trigger` | Pause exploration goal dispatch. |
| `/exploration/resume` | `std_srvs/srv/Trigger` | Resume exploration using a fresh candidate. |
| `/exploration/reset` | `std_srvs/srv/Trigger` | Clear exploration history and reset the manager. |
| `/navigation/cancel_goal` | `std_srvs/srv/Trigger` | Request cancellation of the current accepted exploration navigation goal. |

### Action

| Action | Type |
|---|---|
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` |

Navigation goals are expressed in the `map` coordinate frame.

## 9. Exploration Control

Pause exploration:

```bash
ros2 service call /exploration/pause \
  std_srvs/srv/Trigger "{}"
```

Resume exploration:

```bash
ros2 service call /exploration/resume \
  std_srvs/srv/Trigger "{}"
```

Reset exploration:

```bash
ros2 service call /exploration/reset \
  std_srvs/srv/Trigger "{}"
```

Request cancellation of an accepted exploration navigation goal:

```bash
ros2 service call /navigation/cancel_goal \
  std_srvs/srv/Trigger "{}"
```

Pausing exploration does not automatically cancel an active Nav2 goal. Cancellation is asynchronous, and a successful service response only confirms that the cancellation request has been sent.

Resetting the exploration manager does not reset the internal state of the Nav2 goal client.

## 10. Mission Integration

The mission subsystem is expected to coordinate exploration, object approach, manipulation and navigation to the corresponding bins.

The proposed integration sequence is:

1. Allow frontier-based exploration during the search stage.
2. Receive detected object positions from the perception subsystem.
3. Pause exploration when a target object is selected.
4. Cancel any active exploration navigation goal and wait for termination.
5. Allow the mission subsystem to send a navigation goal to Nav2.
6. Perform the manipulation task.
7. Resume exploration when appropriate.

Navigation control must be coordinated to prevent the mission subsystem and exploration goal client from issuing conflicting goals.

This integration sequence is proposed and has not yet been fully implemented.

## 11. Current Development Status

### Implemented

- LiDAR data monitoring.
- SLAM Toolbox launch and configuration.
- Nav2 launch and configuration.
- Frontier detection and visualisation.
- Exploration goal selection.
- Simulated exploration state management.
- Nav2 action client with goal validation.
- Dry-run navigation mode.
- Exploration pause, resume and reset services.
- Navigation goal cancellation interface.
- Mock nodes for offline testing.

### Remaining Work

- Connect actual Nav2 action results to the exploration manager.
- Replace simulated navigation outcomes with real navigation feedback.
- Coordinate navigation control between exploration and mission.
- Improve cancellation handling and repeated-goal management.
- Confirm `/odom` or `/merged_odom` as the final odometry interface.
- Confirm robot base frame configuration.
- Verify the depth-camera obstacle layer integration.
- Complete simulation and real-robot integration testing.

The current exploration manager should not be used for unattended live autonomous exploration until real navigation feedback and cancellation handling have been integrated and tested.

## 12. License

Apache License 2.0.
