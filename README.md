# Team 5 – Robotic Systems Design Project (AERO62520)

Leo Rover + myCobot 280 Pi that autonomously finds three coloured objects on
pedestals, carries each back to the start and drops it in the matching bin.
ROS 2 Jazzy · Ubuntu 24.04 · Gazebo Harmonic.

## Layout

This repo **is** a colcon workspace: clone it, build from the repo root.

```
.
├── docs/
│   ├── network.md          machines, addresses, how to connect
│   ├── potential-design/   architecture, data flow, development plan (provisional)
│   ├── robot-snapshots/    what's running on the real robot (node/topic lists, TF trees)
│   ├── setup-docs/         course lab guides
│   └── *.pdf, *.xlsx       ConOps, problem statement, requirements spreadsheet
└── src/    our ROS 2 packages
```

## Working on a subsystem

Each subsystem (perception, manipulator, lidar SLAM, ...) is built on its own branch off `main`:

```bash
git switch main && git pull
git switch -c <subsystem>        # e.g. perception, manipulator, slam
# add your package(s) under src/
```

The design in `docs/potential-design/` is provisional: the overall topology holds, but node
names, topics and message types get settled by each subsystem owner. When your interface
changes, update `docs/potential-design/architecture.md` on your branch too.

## Build

```bash
source /opt/ros/jazzy/setup.bash
source ~/leosim_ws/install/setup.bash   # Leo packages (leo_description, simulator)
cd <this repo>
colcon build --symlink-install
source install/setup.bash
```
