# Development plan (v2)

> **Status: provisional.** The decisions and task order below are our current best guess. Each
> subsystem owner may change the details of their part; update this file when they do.

## Team and branches

| Subsystem | Owner | Tasks |
|---|---|---|
| Perception: colour and object detection, getting coordinates | `Tosam` | 5 (and the perception half of 4c) |
| Manipulator: grabbing objects from their coordinates | `Haoming` | 6 |
| Lidar SLAM, Navigation | `Yutong` | 4 (except the perception half of 4c) |
| Everything else: robot model, sim, mission, integration | `<not yet assigned>` | 1–3, 7–10 |

Each owner works on a branch off `main` (for example `perception`, `manipulator`, `slam`),
adds their own packages under `src/`, and merges back once their task's **Done** check passes.
Interfaces between subsystems are listed in `architecture.md`, section 2.

## Decisions so far

| Area | Decision |
|---|---|
| Compute | Intel NUC only (no Jetson), mounted under the rover near the centre |
| Network | Arm Pi ↔ NUC over Ethernet. **For now** the NUC reaches the rover Pi over the rover's Wi-Fi hotspot. **Planned:** an Ethernet switch, so the NUC, arm Pi and rover Pi are all wired, and any team laptop can plug in. Laptop only watches (RViz, logs) and sends start/stop. Details in `../network.md` |
| Layout | Lidar flat on the top plate. Four rods hold a platform above it; the arm and a forward-facing RealSense sit on that platform |
| Rough measurements | Camera (D435) and arm base both ~251 mm above the floor; camera in front of the arm, facing forward. Rover top plate 191 mm. Lidar: RPLidar A2M12 (minimum range 0.2 m), scan plane 221 mm, centre 140 mm behind the front of the front wheels; arm base at about the same position. Lidar rods: 9 mm diameter, 45 mm from the lidar centre, so they never appear in the scan but block ~46° (~87 % visible). Bins: 20 × 20 × 20 cm, 15 × 15 cm opening. Pedestals assumed to be upturned bins (top at 200 mm, 20 × 20 cm). The lidar can't see pedestals or bins |
| Objects | Provisional: 30×30×60 mm cuboids and/or 30×30×30 mm cubes, very light. Colours green, yellow, and blue (preferred over red, see below). The assessors place them, so a cuboid may be standing or lying flat. Gripper minimum opening is smaller than 30 mm |
| Environment | We choose nothing: obstacles, pedestals, bin layout and start pose are all set by the assessors. Obstacles may include cones (wider at the bottom than the lidar sees) |
| Footprint | Nothing protrudes beyond the wheels, except the arm while grasping. Nav2 footprint = the Leo's wheel outline; the arm must be stowed inside it while driving |
| Robot model | URDF with simple shapes and measured numbers (xacro properties), grown one feature at a time. When the mechanical design is frozen, read the positions from CAD and optionally use the platform STL as the visual. Final camera and arm positions come from calibration on the real robot |
| Arm model | `mycobot_description` from `elephantrobotics/mycobot_ros2` (humble branch): `mycobot_280_pi_adaptive_gripper.urdf` |
| Arm control | Real arm: teammate's `real_point_arm` (pymycobot on the arm Pi). Sim arm: our own version, for learning. Both sit behind one `arm_controller` interface. Top-down grasp: gripper pointing down, stop 3–5 cm above the object, move straight down, close, lift. Rotate the wrist to match a cuboid's yaw. Hand test: the real arm reaches an object at the pedestal centre. Fixed poses / simple IK first; MoveIt only if needed |
| Grasp in Gazebo | Attach/detach the object (`DetachableJoint`), no physics-based grasping |

## Tasks

Each task ends with a check tied to requirement IDs (from the DR spreadsheet).
Tasks 4–6 can run in parallel once task 3 is done.

### 1. Architecture and interfaces
- `architecture.md`: every node, which computer runs it, its topics and actions (name + message type), the TF tree with rough mount offsets, the mission states, and how start/stop/e-stop work.
- **Done when:** every arrow in `data-flow.html` has a topic name and message type, and the team agrees.

### 2. Robot model and arena in simulation
- `team5_description`: Leo + lidar + rods/platform + camera + arm (rough measurements are fine for now).
- `team5_gazebo`: arena world with obstacles, pedestals, three coloured objects, bins.
- Arm reach check in RViz: can the gripper reach the pedestal top and the inside of a bin from the platform? **Tight:** top-down reaches the pedestal centre by hand; check the far edge and corners with a realistic 3–5 cm parking gap, and that the arm passes over the camera without hitting it. Approach each pedestal from the side the object sits closest to.
- **Done when:** the robot spawns in Gazebo, RViz shows the full TF tree, `/scan` and camera images are published, and the reach check is written up.

### 3. Walking skeleton (mission with fake subsystems)
- `team5_mission`: state machine Start → Search → Approach → Grasp → Return → Place → (repeat) → Done. Each step calls a fake that just reports success.
- Start/stop commands from the laptop.
- **Done when:** three fake objects are "collected" end-to-end in sim, the mission stops itself (RQ4.3), and the stop command halts the robot (RQ4.4).

### 4. Navigation (replace the fakes)
- 4a. SLAM + Nav2 driving to goals. Check the rod shadows on the real `/scan`; filter out the rods with `laser_filters` if they sit beyond the lidar's minimum range. **Required:** add the D435 depth data to Nav2's obstacle layer, because the lidar slice misses the pedestals, the bins and cone bases. **Done:** 5/5 goals reached in an unseen layout with cones, with no collisions (RQ3.1, RQ3.4, RQ7.1).
- 4b. Search strategy (waypoints with a 360° camera sweep, or frontier exploration). **Done:** all three pedestals found in three different layouts (RQ3.2).
- 4c. Bin localisation: at mission start, look at the bins and store each bin's colour and map position (we don't know the layout in advance). **Done:** correct position for all three bins in three different sim layouts (RQ2.3).
- 4d. Return to the matching bin and line up with it. **Done:** stops within ±X cm of the bin's drop pose (RQ3.3).

### 5. Perception
- 5a. Record rosbags of the real objects and bins with the RealSense in the lab (do this early, it doesn't need anything else).
- 5b. HSV colour detector, tuned on those bags. **Done:** correct colour for all objects and bins in the bags (RQ2.1–2.3).
- 5c. 3D locator: pixel + depth → point on the map. Reject blobs by size first (bins are 20 cm across, objects 3–5 cm; a bin blob reaches the floor), then ignore anything in the stored bin area. **Done:** position error below X cm in sim.

### 6. Arm
- 6a. Real arm: the teammate's `real_point_arm` already runs the grasp sequence. We add `arm_controller` on the NUC (map point → arm-base coordinates → his topic, wait for the result), and calibrate the `base_link → arm base` transform by commanding known poses and measuring where the gripper ends up.
- 6b. Sim arm (learning): our own version of the same sequence in Gazebo (inverse kinematics, joint commands, attach/detach), behind the same `arm_controller` interface.
- 6c. Final approach: camera-guided alignment with the pedestal before grasping.
- 6d. Place: drop into the bin. **Done:** 9/10 bench grasps and places (RQ1.1–1.3).

### 7. Integrated simulation
- All fakes replaced. **Done:** 3/3 objects binned within 20 min in three layouts.

### 8. Hardware bring-up (overlaps 4–6)
- Rover + lidar + SLAM in the arena; RealSense on the NUC; arm over Ethernet; rover over Wi-Fi until the switch arrives, then over Ethernet; clocks synced (chrony).
- **Done:** every subsystem's sim check repeated on hardware.

### 9. Mechanical and power, finalised
- Measure the real mounts → update the URDF. Power solution for every part. 20-minute battery test.
- **Done:** RQ5.1, RQ6.1.

### 10. Integrated hardware
- Full runs, fix what breaks, repeat until the verification matrix passes; rehearse the demo.

## Open questions
- Confirm the pedestals really are upturned bins.
- Gripper's maximum opening (must be comfortably above 30 mm) and the gripper's length past the arm flange.
- Final object choice and red vs blue (confirm on rosbags of the real objects and bins).
- Who owns power?
- When do we get the Ethernet switch, and where on the robot does it go (it also needs power)?
