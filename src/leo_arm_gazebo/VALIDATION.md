# Repair validation

- Before repair, Gazebo MeshManager loaded joint1_pi.dae and joint5.dae with zero vertices and zero submeshes.
- After Assimp triangulation / transform baking, Gazebo MeshManager loaded all 15 OBJ visual meshes with nonzero geometry. Referenced PNG textures were copied alongside the meshes.
- New package built successfully in mycobot_ws; ros2 pkg prefix resolves its install directory there.
- Gazebo reported entity creation successful; state publisher initialized; no Error/Unable/Failed messages in final launch log.
- Simulation joint feedback reached 0.1700 rad for a 0.2 rad test command (0.03 rad test tolerance).
- GUI process started. Desktop screenshot capture failed, so final visual inspection is still pending.
- Contact grasping, collision fidelity, and full rover integration remain outside this repair.

Follow-up: first OBJ conversion changed Z-up to Y-up and broke assembly. Regenerated with IGNORE_UP_DIRECTION=true. joint2/3/6 converted bounds match original Gazebo DAE bounds. Geometry-loading alone was insufficient to validate assembly.

## Empty-scene motion check

Run check.py with the ROS Jazzy and mycobot_ws overlays sourced in the same
ROS_DOMAIN_ID as a dedicated, freshly launched Gazebo instance. It sends
commands on /arm_sim only. It samples the starting pose, tests each axis
individually with a +0.18 rad move and return, then checks two coupled
finger positions and return. Pass requires 0.3 s within 0.035 rad.
Do not run it while another controller is commanding that instance.

Result: 14 of 15 checks passed. All six outbound moves and all three finger
checks passed. J2 (joint3_to_joint2) return timed out with -0.038 rad error.
This checks simulated position feedback, not physical grasping.

## Fixed-block lift probe

The original J2 zero command settled at -0.039 rad both before and after a
move. With simulation P gains of 16 for J2-J4, all 15 empty-motion checks
passed in one fresh headless run (J2 return error 0.022 rad). The distal
finger collision boxes now follow their visible contact pads. These gains
and collision dimensions are for simulation only.

On a fresh isolated instance, the fixed-block probe held the 30 mm block
at z=0.4665 m one second after lifting, from z=0.4150 m on the pedestal.
This is one successful pickup, not a repeatability or placement test.

To reproduce, launch the current scene on a dedicated ROS domain and
Gazebo partition. In another terminal with the same domain, partition
and ROS overlays, run `python3 lift_probe.py` from this source package.
Start from a reset scene with no other arm command publishers. The script
uses joint targets in radians from poses.json and measures the actual
block pose through Gazebo transport. Restart the world before repeating.

## Fixed-block pick and place

In both terminals, source ROS Jazzy and mycobot_ws/install/setup.bash.
Use matching ROS_DOMAIN_ID and GZ_PARTITION values on a dedicated simulation
instance. In the first terminal run `ros2 launch leo_arm_gazebo sim.launch.py`
and in the second run `ros2 run leo_arm_gazebo pick_place_check`.
Restart the scene before every run; do not run another arm command publisher
on that instance.

The node reads pick_place_poses.json, drives the fixed simulated sequence
on /arm_sim, and verifies the Gazebo red_block pose: a lift above the
pedestal, a held pose above the box before release, and a settled centre
within the bin after retract and return. Joint feedback timestamps advance
the trajectory; a wall-time deadline still detects a stalled simulation.
This is a fixture-specific simulation check, not the real robot task node.

Final simulation-time version: 2/2 fresh isolated runs passed, including
transfer under concurrent simulator load. Settled block centres were
(0.0115, 0.1961, 0.3200) m and (0.0077, 0.2010, 0.3200) m; both runs
returned to home with maximum arm error 0.016 rad. The installed
executable and pose configuration were verified after the package build.
