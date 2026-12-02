# Team 5 – Robotic Systems Design Project (AERO62520)

Leo Rover + myCobot 280 Pi that autonomously finds three coloured objects on
pedestals, carries each back to the start and drops it in the matching bin.
ROS 2 Jazzy · Ubuntu 24.04 · Gazebo Harmonic.

## Layout

This repo **is** a colcon workspace: clone it, build from the repo root.

```
.
├── docs/   requirements, ConOps, plan, lab setup guides
└── src/    our ROS 2 packages (added one at a time as the plan needs them)
```

## Build

```bash
source /opt/ros/jazzy/setup.bash
source ~/leosim_ws/install/setup.bash   # Leo packages (leo_description, simulator)
cd <this repo>
colcon build --symlink-install
source install/setup.bash
```
