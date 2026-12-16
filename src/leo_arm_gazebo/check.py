"""Exercise the six axes and coupled fingers in an empty Gazebo scene."""
import json
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


def main():
    share = Path(get_package_share_directory('leo_arm_gazebo'))
    names = json.loads((share / 'joints.json').read_text())
    axes, fingers = names[:6], names[6:]
    neutral = dict.fromkeys(names, 0.0)
    rclpy.init()
    node = rclpy.create_node('arm_sim_check')
    latest = {}
    sequence = 0

    def feedback(msg):
        nonlocal latest, sequence
        latest = dict(zip(msg.name, msg.position))
        sequence += 1

    node.create_subscription(JointState, '/arm_sim/joint_states', feedback, 10)
    pubs = {j: node.create_publisher(Float64, f'/arm_sim/{j}/target', 10)
            for j in names}

    def settle(label, targets, watched, timeout=6, baseline=None):
        deadline = time.monotonic() + timeout
        since = None
        seen = sequence
        errors = {}
        while time.monotonic() < deadline:
            for j, value in targets.items():
                pubs[j].publish(Float64(data=value))
            rclpy.spin_once(node, timeout_sec=0.05)
            if sequence == seen:
                continue
            seen = sequence
            errors = {j: latest.get(j, math.inf) - targets[j] for j in watched}
            good = all(abs(err) <= 0.035 for err in errors.values())
            if baseline is not None:
                good = good and all(
                    (latest.get(j, baseline[j]) - baseline[j])
                    * math.copysign(1, targets[j] - baseline[j]) >= 0.06
                    for j in watched
                )
            if good:
                since = since or time.monotonic()
                if time.monotonic() - since >= 0.3:
                    print(f'PASS {label}: max error {max(map(abs, errors.values())):.3f} rad', flush=True)
                    return True
            else:
                since = None
        print(f'FAIL {label}: errors (rad) { {j: round(v, 3) for j,v in errors.items()} }', flush=True)
        return False

    failed = False
    try:
        # Establish a fresh simulated baseline before sending any motion.
        deadline = time.monotonic() + 15
        while not all(math.isfinite(latest.get(j, math.inf)) for j in names):
            if time.monotonic() >= deadline:
                raise RuntimeError('Missing complete Gazebo joint feedback')
            rclpy.spin_once(node, timeout_sec=0.1)
        # Gravity can offset unloaded joints under the current proportional control.
        for j in names:
            neutral[j] = latest[j]
        for index, j in enumerate(axes, 1):
            targets = dict(neutral)
            baseline = dict(latest)
            targets[j] = baseline[j] + 0.18
            failed |= not settle(f'J{index} move', targets, [j], baseline=baseline)
            failed |= not settle(f'J{index} return', neutral, [j])
        for angle in (-0.18, 0.10):
            baseline = dict(latest)
            targets = dict(neutral)
            targets.update(zip(fingers, (angle, angle, -angle, -angle, -angle, angle)))
            failed |= not settle(f'gripper {angle:+.2f}', targets, fingers, baseline=baseline)
        failed |= not settle('gripper return', neutral, fingers)
    finally:
        for j, value in neutral.items():
            pubs[j].publish(Float64(data=value))
        node.destroy_node()
        rclpy.shutdown()
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
