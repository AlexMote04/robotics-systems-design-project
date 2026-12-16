# Manipulator evidence

**Team 5 · Preliminary Design Review · WP4 · RQ1.1 and RQ1.2**  
Companion to *Software Design Optioneering*, page 4, “Grasping and placement”.

| Report claim | Open the evidence | What it shows |
| --- | --- | --- |
| Two fixed-scene transfers | [Validation record](src/leo_arm_gazebo/VALIDATION.md#fixed-block-pick-and-place) · [Gazebo package](src/leo_arm_gazebo) | Two fresh scenes passed the lift, transfer, placement and return checks. |
| Six approach offsets | [Mock test](docs/arm-evidence/check_arm.py) · [Recorded output](docs/arm-evidence/offline_checks.txt) | The driver continued the descent for all six offsets. Four left no positive clearance in the example. |
| One real-arm grasp | [Video, 28 s](docs/arm-evidence/real-arm-grasp.mp4) · [Approach photo](docs/arm-evidence/bench-approach.jpg) · [Grip photo](docs/arm-evidence/bench-grip.jpg) | The gripper lifts a green block clear of the supporting surface and retains it as the arm rises. |

## Real-arm bench recording

| 00:10 · Gripper at the block | 00:14.5 · Block lifted | 00:18 · Block still held |
| :---: | :---: | :---: |
| ![Jaws around the green block](docs/arm-evidence/grasp-10s.jpg) | ![Block clear of its support](docs/arm-evidence/grasp-14s.jpg) | ![Green block held by the raised arm](docs/arm-evidence/grasp-18s.jpg) |

[Open the full recording](docs/arm-evidence/real-arm-grasp.mp4) and select **Download raw file** if the player is unavailable. These three frames come from the same continuous recording. The viewing copy is upright, cropped at the edges and muted for privacy. It retains all 849 frames in order. The two linked photographs are separate views of the bench setup.

**Scope.** The video demonstrates one pickup. It does not establish autonomous navigation, correct-bin placement or repeatability. RQ1.1 still requires at least 9 successful lifts without pushing in 10 trials per object. RQ1.2 requires at least 9 correct drops in 10 trials per colour.

## What the six mock trials measure

The [controller](src/leo_manipulation/leo_manipulation/point_arm.py) received a nominal pre-grasp at X = 60 mm, Z = 100 mm. The script changed the reported X position after the approach and recorded the next command. It treats X as the jaw closing axis. For a 30 mm block centred in a 45 mm opening, the ideal clearance on either side is (45 − 30) / 2 = **7.5 mm**. The smaller gap after an offset is 7.5 − |offset|, in millimetres.

| Injected X error (mm) | Commanded X at descent (mm) | Smaller gap (mm) |
| ---: | ---: | ---: |
| −8.0 | 52.0 | −0.5 |
| −7.5 | 52.5 | 0.0 |
| −4.1 | 55.9 | +3.4 |
| +4.1 | 64.1 | +3.4 |
| +7.5 | 67.5 | 0.0 |
| +8.0 | 68.0 | −0.5 |

All six commands descended to Z = 50 mm and returned `holding_unverified`. In the log, `PASS` means the script observed the expected command sequence. A zero gap leaves no room for additional error. A negative gap indicates geometric overlap in the example. The mock has no contact physics. This is why the proposed design checks pose error before descent and uses jaw feedback after lifting.

### Reproduce the output without hardware

Run from the repository root on the `manipulator` branch with Python 3. The script substitutes ROS callbacks, the SDK and time. It needs no ROS installation or serial connection. The recorded output has a four-line header, six baseline checks and the six offset trials. The final command prints nothing on an exact match.

```bash
driver=src/leo_manipulation/leo_manipulation/point_arm.py
evidence=docs/arm-evidence
sha256sum "$driver"
python3 -I -B "$evidence/check_arm.py" "$driver" > /tmp/arm-replay.txt
tail -n +5 "$evidence/offline_checks.txt" | diff -u - /tmp/arm-replay.txt
```

The local driver digest is recorded in the log. The branch used for comparison was [95b9d1f](https://github.com/AlexMote04/robotics-systems-design-project/commit/95b9d1f264e8a4b0c3f1b27726bd5bec61a5489f).

## Gazebo transfer check

[Build and launch instructions](src/leo_arm_gazebo/README.md#reproduce-the-transfer) · [Test code](src/leo_arm_gazebo/pick_place_check.py) · [Fixed poses](src/leo_arm_gazebo/pick_place_poses.json)

The test reads the simulated red block pose during lift, before release and after return. The bin centre is (0, 0.230) m. The final check requires horizontal error below 40 mm on each axis, height between 310 and 340 mm and drift below 5 mm per axis across two readings.

| Original fresh scene | Settled centre (x, y, z) in metres | Outcome |
| --- | --- | --- |
| 1 | (0.0115, 0.1961, 0.3200) | In bin, arm returned home |
| 2 | (0.0077, 0.2010, 0.3200) | In bin, arm returned home |

The [full log](src/leo_arm_gazebo/VALIDATION.md) preserves the earlier joint return failure and the subsequent tuning. The two results above apply to a fixed simulated workcell with estimated collision geometry. They are separate from the physical bench recording.

**Reproduction on 16 December 2026.** A separate clean build and headless replay also passed. [View the unedited test output](docs/arm-evidence/gazebo_replay.txt) for the pose at each phase. This replay is additional to the two runs cited on page 4.
