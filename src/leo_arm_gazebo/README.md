# Fixed-block pick and place in Gazebo

[Evidence index](../../ARM_EVIDENCE.md) · [Recorded results](VALIDATION.md#fixed-block-pick-and-place) · [Test driver](pick_place_check.py) · [Joint targets](pick_place_poses.json)

The test follows one 30 mm red block from a pedestal into a bin. It reads the block pose from Gazebo, so a completed joint trajectory alone cannot pass the test. The original validation log records two successful transfers in two fresh scenes.

## Reproduce the transfer

Use Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic with the ROS–Gazebo bridge. The repository root is the colcon workspace. Keep [leo_manipulation](../leo_manipulation) alongside this package for its shared [sequence](../leo_manipulation/leo_manipulation/pick_place_flow.py). The converted meshes are included.

From the repository root, build once and start the simulation in terminal 1.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to leo_arm_gazebo
bash src/leo_arm_gazebo/start.sh gui:=false
```

For a graphical view, omit `gui:=false`. After the scene has loaded, run the following in terminal 2 from the same repository root.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=55 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=leo_arm_lab
ros2 run leo_arm_gazebo pick_place_check
```

The test exits with status 0 and prints `PASS placed in bin and returned home` on success. Restart the scene for each trial. Use only one controller per scene. All motion commands here use the simulation namespace `/arm_sim`.

## What the test checks

| Stage | Test against the simulated block pose |
| --- | --- |
| Start | Within 10 mm on each axis of (0.220, 0, 0.415) m in the world frame |
| Lift | More than 40 mm above the initial height at both readings, one second apart |
| Transfer | Within 35 mm of the bin centre on each horizontal axis and at least 390 mm high |
| After release and return | Both readings within 40 mm of the bin centre on each horizontal axis, height strictly between 310 and 340 mm, change below 5 mm on every axis over one second |

The arm is fixed to a 350 mm platform. The simulated fingers use contact pads and a free block with gravity. The fixture uses estimated inertias, gains and collision geometry. These results cover the fixed scene only. See [the coordinate demo](COORDINATE_DEMO.md) for the separate simulated point interface.

## Model sources

[Provenance](PROVENANCE.md) identifies the original URDF revision and conversion method. The [Elephant Robotics licence](LICENSE.ElephantRobotics) covers the vendor-derived geometry. For optional regeneration, set `MYCOBOT_DESCRIPTION` to the vendor package directory, compile `c++ flatten_mesh.cpp -lassimp -o flatten_mesh` in this directory, then run `python3 generate.py`. Normal builds use the supplied files.
