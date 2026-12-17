#!/usr/bin/env python3
"""Guarded fixed-orientation PointStamped pick/place for the Pi lab workcell."""

import argparse
import json
import math
import time
from pathlib import Path

FRAME = 'arm_base'
UPRIGHT_POSE_MM_DEG = (45.5, -66.4, 423.0, -85.84, 45.95, -90.88)


class TargetNotReached(RuntimeError):
    """The arm stopped with valid feedback outside the target tolerance."""


class MotionNotExecuted(TargetNotReached):
    """Stopped feedback shows no motion and the target remains unmet."""


def vector(values, size, name):
    if (not isinstance(values, (list, tuple)) or len(values) != size
            or any(type(v) not in (float, int) or not math.isfinite(v) for v in values)):
        raise ValueError(f'{name}: expected {size} finite numbers')
    return list(values)


def angle_error(a, b):
    return abs((a - b + 180) % 360 - 180)


def make_plan(operation, point_m, current, config):
    """Return Cartesian SDK waypoints, without opening a serial connection."""
    if operation not in ('pick', 'place'):
        raise ValueError('Expected pick or place')
    target = [1000 * x for x in vector(point_m, 3, 'target in metres')]
    current = vector(current, 6, 'current SDK pose')
    offset = vector(config['jaw_minus_sdk_mm'], 3, 'jaw_minus_sdk_mm')
    attitude = vector(config['orientation_deg'], 3, 'orientation_deg')
    lower = vector(config['jaw_min_mm'], 3, 'jaw_min_mm')
    upper = vector(config['jaw_max_mm'], 3, 'jaw_max_mm')
    transit = vector([config['transit_z_mm']], 1, 'transit_z_mm')[0]
    release = vector([config['release_above_rim_mm']], 1, 'release_above_rim_mm')[0]
    if any(a >= b for a, b in zip(lower, upper)) or release <= 0:
        raise ValueError('Invalid workcell bounds or release clearance')
    if max(angle_error(a, b) for a, b in zip(current[3:], attitude)) > 2:
        raise ValueError('Start orientation differs from configured grip orientation')
    jaw = [a + b for a, b in zip(current[:3], offset)]
    if operation == 'place':
        target[2] += release
    if transit < max(jaw[2], target[2] + 10):
        raise ValueError('Transit height must clear start and target by design')

    def sdk_pose(p):
        if any(not a <= v <= b for a, v, b in zip(lower, p, upper)):
            raise ValueError(f'Jaw point outside configured workcell: {p}')
        return [round(v - delta, 2) for v, delta in zip(p, offset)] + attitude

    sdk_pose(jaw)  # Check the current point as well as all planned endpoints.
    return [
        ('vertical clearance', sdk_pose([*jaw[:2], transit])),
        ('above target', sdk_pose([*target[:2], transit])),
        ('target', sdk_pose(target)),
        ('vertical retreat', sdk_pose([*target[:2], transit])),
    ]


def make_sdk_move_plan(point_m, current):
    """Single linear SDK move to an absolute target, retaining live orientation."""
    current = vector(current, 6, 'current SDK pose')
    target = vector(
        [round(1000 * x, 2) for x in vector(point_m, 3, 'SDK target in metres')],
        3, 'SDK target in millimetres')
    # Recorded hardware poses exceed the old provisional XYZ box.
    # The controller determines IK/path feasibility; arrival is checked below.
    return [('move', [*target, *current[3:]])]



def make_sdk_pose_plan(pose_mm_deg):
    """Full SDK pose in the base frame: XYZ millimetres, RX/RY/RZ degrees."""
    pose = vector(pose_mm_deg, 6, 'SDK target pose in millimetres/degrees')
    if any(abs(angle) > 180 for angle in pose[3:]):
        raise ValueError('SDK orientation angles must be between -180 and 180 degrees')
    return make_sdk_move_plan([value / 1000 for value in pose[:3]], pose)



def make_grasp_here_plan(current):
    """Descend 50 mm, lift to the measured starting pose, then move upright."""
    start = vector(current, 6, 'SDK starting pose in millimetres/degrees')
    lower = start.copy()
    lower[2] = round(start[2] - 50.0, 2)
    return [
        ('descend 50 mm', lower),
        ('lift to start', start),
        ('move upright while holding', list(UPRIGHT_POSE_MM_DEG)),
    ]



def make_sdk_direct_plan(operation, point_m, current):
    """Plan a short move to a point expressed at the controller's end reference."""
    if operation not in ('pick', 'place'):
        raise ValueError('Expected pick or place')
    current = vector(current, 6, 'current SDK pose')
    target = [round(1000 * x, 2) for x in vector(point_m, 3, 'SDK target in metres')]
    # Nearby commissioning only: don't attempt a long move or wrist rotation.
    if math.dist(current[:3], target) > 60:
        raise ValueError('Target is more than 60 mm away; move to a nearby clear pose manually first')
    clearance_z = max(current[2], target[2] + 20)
    attitude = current[3:]
    points = [
        ('vertical clearance', [*current[:2], clearance_z]),
        ('above target', [*target[:2], clearance_z]),
        ('target', target),
        ('vertical retreat', [*target[:2], clearance_z]),
    ]
    for _, p in points:
        if math.dist(current[:3], p) > 65:
            raise ValueError('Approach leaves the short-range test envelope')
        if not (-280 <= p[0] <= 280 and -280 <= p[1] <= 280 and -70 <= p[2] <= 412):
            raise ValueError('Waypoint exceeds the nominal SDK coordinate limits')
    return [(label, [*p, *attitude]) for label, p in points]



def build_config(sdk_pose, reference_mm, lower, upper, transit, release):
    """Calibrate a translation for one fixed gripper orientation."""
    sdk_pose = vector(sdk_pose, 6, 'SDK calibration pose')
    reference = vector(reference_mm, 3, 'measured jaw reference')
    config = {
        'jaw_minus_sdk_mm': [round(a-b, 3) for a, b in zip(reference, sdk_pose[:3])],
        'orientation_deg': sdk_pose[3:],
        'jaw_min_mm': lower,
        'jaw_max_mm': upper,
        'transit_z_mm': transit,
        'release_above_rim_mm': release,
    }
    make_plan('pick', [x/1000 for x in reference], sdk_pose, config)
    return config


def configure(path, reference_pose=None):
    """Use a recorded SDK pose or read it once from a stationary robot."""
    if path.exists():
        raise SystemExit(f'{path} already exists; choose a new file')
    arm = None
    if reference_pose is None:
        from pymycobot.mycobot280 import MyCobot280
        arm = MyCobot280('/dev/ttyAMA0', 1000000)
        if arm.is_moving() != 0:
            raise SystemExit('Arm is not confirmed stationary')
        first = vector(arm.get_coords(), 6, 'SDK calibration pose')
    else:
        first = vector(reference_pose, 6, 'recorded SDK calibration pose')
    print('SDK reference pose:', first, flush=True)
    print('All positions below are millimetres in the PHYSICAL SDK base axes.')
    def xyz(prompt):
        return vector([float(v) for v in input(prompt).split()], 3, prompt)
    try:
        reference = xyz('Measured centre of reference block (x y z): ')
        lower = xyz('Lower bounds of the checked jaw workspace (x y z): ')
        upper = xyz('Upper bounds of the checked jaw workspace (x y z): ')
        transit = float(input('Clear transit Z: '))
        release = float(input('Release height above box rim: '))
        second = first
        if arm is not None:
            second = vector(arm.get_coords(), 6, 'SDK calibration pose')
            if (arm.is_moving() != 0
                    or max(abs(a-b) for a,b in zip(first[:3],second[:3])) > 1
                    or max(angle_error(a,b) for a,b in zip(first[3:],second[3:])) > 1):
                raise ValueError('Arm pose changed during calibration; nothing saved')
        config = build_config(second, reference, lower, upper, transit, release)
        with path.open('x') as file:
            json.dump(config, file, indent=2)
            file.write('\n')
    except (OSError, ValueError, EOFError) as exc:
        raise SystemExit(str(exc)) from exc
    print(f'Saved {path}. Start in preview mode before enabling motion.')



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--sdk-direct', action='store_true',
                        help='Nearby lab test in arm_sdk; point is the SDK end reference')
    parser.add_argument('--reference-sdk-pose', type=float, nargs=6,
                        help='Recorded SDK xyz in mm and orientation in degrees; with --configure')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--move-only', action='store_true',
                      help='Accept direct moves, grasp requests, and move-and-place requests')
    mode.add_argument('--execute', action='store_true',
                      help='Allow motion after operator confirms each preview')
    mode.add_argument('--configure', action='store_true',
                      help='Read the reference pose and create a calibration file')
    mode.add_argument('--empty-run', action='store_true',
                      help='Run the proposed path with an empty open gripper')
    mode.add_argument('--receive-only', action='store_true',
                      help='Verify ROS point messages without opening the robot serial port')
    args = parser.parse_args()
    if args.move_only:
        args.sdk_direct = True
    if args.sdk_direct and (args.config is not None or args.configure):
        parser.error('--sdk-direct does not take a calibration file')
    if not args.receive_only and not args.sdk_direct and args.config is None:
        parser.error('--config is required except in --receive-only or --sdk-direct mode')
    if args.reference_sdk_pose is not None and not args.configure:
        parser.error('--reference-sdk-pose requires --configure')
    if args.configure:
        configure(args.config, args.reference_sdk_pose)
        return
    config = None if args.receive_only or args.sdk_direct else json.loads(args.config.read_text())
    expected_frame = 'arm_sdk' if args.sdk_direct else FRAME
    motion_enabled = args.execute or args.empty_run or args.move_only

    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from geometry_msgs.msg import PointStamped
    from std_msgs.msg import Bool, Empty, Float64MultiArray, String

    class PointArm(Node):
        def __init__(self):
            super().__init__('real_point_arm')
            if not args.receive_only:
                from pymycobot.mycobot280 import MyCobot280
                self.arm = MyCobot280('/dev/ttyAMA0', 1000000)
                if motion_enabled:
                    self.arm.set_fresh_mode(0)
                    fresh_mode = self.arm.get_fresh_mode()
                    self.get_logger().info(f'Controller fresh mode: {fresh_mode} (requested 0)')
                    if fresh_mode != 0:
                        self.get_logger().warning(
                            'Controller did not confirm interpolation/queued mode 0; '
                            'check firmware support and communication')
            self.state = 'idle'
            self.pending = None
            self.stopped = False
            self.results = self.create_publisher(String, '/arm_real/result', 10)
            for operation in (('move',) if args.move_only else ('pick', 'place')):
                self.create_subscription(
                    PointStamped, f'/arm_real/{operation}',
                    lambda msg, op=operation: self.request(op, msg), 10)
            if args.move_only:
                for operation in ('move_pose', 'move_and_grasp', 'move_and_place'):
                    self.create_subscription(
                        Float64MultiArray, f'/arm_real/{operation}',
                        lambda msg, op=operation: self.request(op, msg), 10)
                self.create_subscription(
                    Empty, '/arm_real/grasp_here',
                    lambda msg: self.request('grasp_here', msg), 10)
            if motion_enabled:
                self.create_subscription(Bool, '/arm/stop', self.stop, 10)

        def result(self, op, ok, message):
            data = json.dumps(dict(operation=op, ok=ok, state=self.state, message=message))
            self.get_logger().info(data)
            self.results.publish(String(data=data))

        def request(self, op, msg):
            if self.pending is not None or self.state in ('busy', 'fault'):
                self.result(op, False, 'Busy or faulted')
                return
            if op == 'grasp_here':
                self.pending = op, None
                return
            if op in ('move_pose', 'move_and_grasp', 'move_and_place'):
                self.pending = op, list(msg.data)
                return
            if msg.header.frame_id != expected_frame:
                self.result(op, False, f'Expected {expected_frame} in metres')
                return
            if args.execute and self.state != ('idle' if op == 'pick' else 'holding'):
                self.result(op, False, 'Wrong gripper state for requested operation')
                return
            self.pending = op, [msg.point.x, msg.point.y, msg.point.z]

        def stop(self, msg):
            if msg.data:
                self.stopped = True
                self.pending = None
                self.state = 'fault'
                if motion_enabled:
                    self.arm.stop()

        def pose(self):
            raw = None
            error = None
            for attempt in range(5):
                if self.stopped or not rclpy.ok():
                    raise RuntimeError('Stopped')
                raw = None
                try:
                    raw = self.arm.get_coords()
                    return vector(raw, 6, 'SDK pose feedback')
                except (ValueError, TypeError) as exc:
                    error = str(exc)
                    self.get_logger().warning(
                        f'Invalid SDK pose feedback, read {attempt + 1}/5; '
                        f'raw={raw!r}; error={error}')
                # During motion, keep servicing stop requests. Before execution,
                # leave queued requests for the main loop to avoid re-entry.
                if self.state == 'busy':
                    self.check_running()
                if attempt < 4:
                    time.sleep(0.2)
            raise RuntimeError(
                f'SDK pose feedback unavailable after 5 reads; '
                f'last_raw={raw!r}; error={error}')

        def check_running(self):
            rclpy.spin_once(self, timeout_sec=0.)
            if self.stopped or not rclpy.ok():
                raise RuntimeError('Stopped')

        def confirm(self, prompt, word):
            with open('/dev/tty') as tty:
                print(f'{prompt} Type {word} to continue: ', flush=True)
                if tty.readline().strip() != word:
                    raise RuntimeError('Cancelled by operator')
            self.check_running()

        def move(self, label, target, *, require_arrival=True, path_mode=1):
            self.check_running()
            start_pose = self.pose()
            self.get_logger().info(
                f'{label}: command start_mm_deg={start_pose}; '
                f'target_mm_deg={target}; path_mode={path_mode}')
            self.check_running()
            self.arm.send_coords(target, 5, path_mode)
            started_at = time.monotonic()
            timeout = 120.0 if args.move_only else 18.0
            deadline = started_at + timeout
            motion_seen = False
            stationary_since = None
            stationary_pose = None
            actual = None

            while time.monotonic() < deadline:
                time.sleep(.2)
                self.check_running()
                actual = self.pose()
                moving = self.arm.is_moving()
                now = time.monotonic()

                if moving == 1 and not motion_seen:
                    motion_seen = True
                    self.get_logger().info(f'{label}: controller reports motion started')
                if moving != 0:
                    stationary_since = None
                    stationary_pose = None
                    continue

                # Wait for stopped feedback; strict moves also require a stable pose.
                if (stationary_pose is None
                        or (require_arrival and (
                            max(abs(a-b) for a, b in zip(actual[:3], stationary_pose[:3])) > 0.5
                            or max(angle_error(a, b) for a, b in zip(actual[3:], stationary_pose[3:])) > 0.5))):
                    stationary_since = now
                    stationary_pose = actual
                    continue
                if now - stationary_since < 0.6:
                    continue
                # Firmware may still report idle just after accepting a command.
                if not motion_seen and now - started_at < 2.0:
                    continue

                position_error = [round(a-b, 3) for a, b in zip(actual[:3], target[:3])]
                orientation_error = [round(angle_error(a, b), 3)
                                     for a, b in zip(actual[3:], target[3:])]
                # Use unrounded errors to decide whether the target was reached.
                if (max(abs(a-b) for a, b in zip(actual[:3], target[:3])) <= 2
                        and max(angle_error(a, b) for a, b in zip(actual[3:], target[3:])) <= 3):
                    self.get_logger().info(
                        f'{label}: reached {actual}; motion_seen={motion_seen}; '
                        f'xyz_displacement_mm={[round(a-b, 3) for a, b in zip(actual[:3], start_pose[:3])]}')
                    return
                message = (
                    f'{label}: stopped before reaching target; '
                    f'target_mm_deg={target}; actual_mm_deg={actual}; '
                    f'xyz_error_mm(actual-target)={position_error}; '
                    f'orientation_error_deg={orientation_error}')
                try:
                    controller_error = self.arm.get_error_information()
                except Exception as exc:
                    controller_error = f'unavailable ({exc})'
                message += (f'; motion_seen={motion_seen}; '
                            f'start_mm_deg={start_pose}; controller_error={controller_error}')
                if not motion_seen and actual == start_pose:
                    raise MotionNotExecuted(f'{label}: no motion observed; {message}')
                if require_arrival:
                    raise TargetNotReached(message)
                self.get_logger().warning(message)
                return

            raise RuntimeError(
                f'{label}: timed out without confirmed standstill and arrival; '
                f'target_mm_deg={target}; actual_mm_deg={actual}')

        def execute(self, op, plan, initial):
            if op == 'move_and_grasp':
                # Use an angular/joint-space path for the large approach move.
                # Vertical grasp descent and lift retain Cartesian linear mode 1.
                self.move('move to pre-grasp pose', plan[0][1],
                          require_arrival=False, path_mode=0)
                # Match sending a move request followed by a local grasp request:
                # record the actual pose reached, then descend relative to it.
                plan = make_grasp_here_plan(self.pose())
                print(json.dumps(dict(operation=op, grasp_plan=plan), indent=2), flush=True)
            if op in ('grasp_here', 'move_and_grasp'):
                descent, lift, upright = plan
                self.check_running()
                try:
                    opening = self.arm.get_gripper_value()
                except Exception as exc:
                    self.get_logger().warning(f'Gripper opening feedback unavailable: {exc}')
                    opening = None
                already_open = (type(opening) in (int, float)
                                and math.isfinite(opening) and 90 <= opening <= 100)
                self.get_logger().info(f'Gripper opening before grasp: {opening}')
                if already_open:
                    self.get_logger().info('Gripper already open; proceeding to descend')
                else:
                    self.check_running()
                    self.arm.set_gripper_state(0, 15)
                    self.get_logger().info('Gripper open command sent')
                    open_until = time.monotonic() + 1.5
                    while time.monotonic() < open_until:
                        time.sleep(0.1)
                        self.check_running()
                self.move(*descent, require_arrival=False)
                self.check_running()
                self.arm.set_gripper_state(1, 15)
                self.get_logger().info('Gripper close command sent')
                # Allow the jaws time to close before lifting.
                close_until = time.monotonic() + 1.5
                while time.monotonic() < close_until:
                    time.sleep(0.1)
                    self.check_running()
                self.move(*lift, require_arrival=False)
                self.move(*upright, require_arrival=False, path_mode=0)
                return
            if args.move_only:
                self.check_running()
                if self.arm.is_moving() != 0 or self.arm.is_power_on() != 1:
                    raise RuntimeError('Arm is not stationary or power is unavailable')
                if op == 'move_and_place':
                    self.move('move to release pose', plan[0][1],
                              require_arrival=False, path_mode=0)
                    self.check_running()
                    self.arm.set_gripper_state(0, 15)
                    self.get_logger().info('Gripper open command sent after arm stopped')
                    open_until = time.monotonic() + 1.5
                    while time.monotonic() < open_until:
                        time.sleep(0.1)
                        self.check_running()
                    try:
                        self.move(*plan[1], require_arrival=False, path_mode=0)
                    except MotionNotExecuted as exc:
                        return False, f'Gripper open command sent. Upright move failed: {exc}'
                    return True, 'Release and upright move sequence completed. See motion log for pose feedback'
                self.move(*plan[0], path_mode=0 if op == 'move_pose' else 1)
                return
            self.confirm('Check the full path and confirm the base is stationary.', 'MOVE')
            if args.empty_run:
                self.confirm('Verify that the jaws are already open and empty.', 'EMPTY')
            actual = self.pose()
            if (self.arm.is_moving() != 0 or self.arm.is_power_on() != 1
                    or max(abs(a-b) for a,b in zip(actual[:3], initial[:3])) > 1
                    or max(angle_error(a,b) for a,b in zip(actual[3:], initial[3:])) > 1):
                raise RuntimeError('Arm moved, is not stationary, or power is unavailable')
            if args.empty_run:
                for label, pose in plan:
                    self.move(label, pose)
                return
            for label, pose in plan[:3]:
                if label == 'above target' and op == 'pick':
                    self.arm.set_gripper_state(0, 15)
                    self.confirm('Check that the fingers have opened.', 'OPEN')
                self.move(label, pose)
            self.confirm('Verify alignment at the target before closing.' if op == 'pick'
                         else 'Verify the held block is above the box before releasing.',
                         'CLOSE' if op == 'pick' else 'RELEASE')
            self.arm.set_gripper_state(1 if op == 'pick' else 0, 15)
            self.confirm('Check that the block is gripped.' if op == 'pick'
                         else 'Check that the block is released and the fingers are open.', 'CHECKED')
            self.move(*plan[3])
            self.confirm('Verify the block stayed held.' if op == 'pick'
                         else 'Verify the block is in the box.', 'OK')

        def serve(self):
            if args.move_only:
                self.get_logger().info('Ready: /arm_real/move (arm_sdk, metres; executes immediately)')
                self.get_logger().info(
                    'Ready: /arm_real/move_pose (SDK base frame; '
                    'Float64MultiArray [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]; '
                    'path_mode=0; executes immediately)')
                self.get_logger().info(
                    'Ready: /arm_real/grasp_here (Empty; ensure open, descend 50 mm, '
                    'close, lift, move upright while holding)')
                self.get_logger().info(
                    'Ready: /arm_real/move_and_grasp (Float64MultiArray; '
                    'pre-grasp pose in mm/deg; finishes with upright move while holding)')
                self.get_logger().info(
                    'Ready: /arm_real/move_and_place (Float64MultiArray; '
                    'release pose in mm/deg; opens gripper after standstill, then moves upright)')
                current = self.pose()
                self.get_logger().info(f'Current SDK pose (mm, deg): {current}')
                x, y, z = (current[0]/1000, current[1]/1000, (current[2]+5)/1000)
                try:
                    make_sdk_move_plan([x, y, z], current)
                except ValueError:
                    self.get_logger().warning('No +Z test command: invalid target coordinates')
                else:
                    self.get_logger().info(
                        'Laptop +Z 5 mm test (check clearance before publishing):\n'
                        'ros2 topic pub --once /arm_real/move geometry_msgs/msg/PointStamped '
                        f'"{{header: {{frame_id: arm_sdk}}, point: {{x: {x:.6f}, y: {y:.6f}, z: {z:.6f}}}}}"')
            else:
                self.get_logger().info(f'Ready: /arm_real/pick and /arm_real/place ({expected_frame}, metres)')
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=.1)
                if self.pending is None:
                    continue
                op, point = self.pending
                self.pending = None
                if args.receive_only:
                    try:
                        mm = vector([1000 * x for x in point], 3, 'target in millimetres')
                    except ValueError as exc:
                        self.result(op, False, str(exc))
                    else:
                        self.result(op, True, f'Received {expected_frame} point (mm): {mm}; no serial connection')
                    continue
                try:
                    current = self.pose()
                    if args.move_only and op == 'grasp_here':
                        plan = make_grasp_here_plan(current)
                    elif args.move_only and op in ('move_pose', 'move_and_grasp', 'move_and_place'):
                        plan = make_sdk_pose_plan(point)
                        if op == 'move_and_place':
                            plan.append(('move upright after release', list(UPRIGHT_POSE_MM_DEG)))
                    elif args.move_only:
                        plan = make_sdk_move_plan(point, current)
                    elif args.sdk_direct:
                        plan = make_sdk_direct_plan(op, point, current)
                    else:
                        plan = make_plan(op, point, current, config)
                except (ValueError, KeyError) as exc:
                    self.result(op, False, str(exc))
                    continue
                print(json.dumps(dict(operation=op, sdk_plan=plan), indent=2), flush=True)
                if not motion_enabled:
                    self.result(op, True, 'Preview only; no motion')
                    continue
                previous_state = self.state
                self.state = 'busy'
                try:
                    outcome = self.execute(op, plan, current)
                except BaseException as exc:
                    if (args.move_only and op in ('move', 'move_pose', 'move_and_place')
                            and isinstance(exc, TargetNotReached)):
                        self.state = previous_state
                        self.result(op, False,
                                    f'{exc}; arm stopped; ready for the next request')
                        continue
                    self.state = 'fault'
                    try:
                        self.arm.stop()
                    except Exception as stop_error:
                        self.get_logger().error(f'Software stop failed: {stop_error}')
                    self.result(op, False, str(exc))
                    if not isinstance(exc, Exception):
                        raise
                else:
                    if op == 'move_and_place':
                        self.state = 'idle'
                        self.result(op, *outcome)
                        continue
                    if op in ('grasp_here', 'move_and_grasp'):
                        self.state = 'holding_unverified'
                        self.result(op, True,
                                    'Grasp command sequence completed; inspect reported pose errors; '
                                    'verify visually whether the object is held')
                        continue
                    self.state = (previous_state if args.move_only else
                                  'holding' if args.execute and op == 'pick' else 'idle')
                    message = ('Target reached; no gripper command' if args.move_only
                               else 'Empty path completed; no gripper command' if args.empty_run
                               else 'Holding block' if op == 'pick' else 'Block placed')
                    self.result(op, True, message)

    rclpy.init()
    node = None
    try:
        node = PointArm()
        node.serve()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
