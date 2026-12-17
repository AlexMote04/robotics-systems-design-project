#!/usr/bin/env python3
"""Coordinate-driven pick and place for the fixed Gazebo workcell."""
import json
import math
from pathlib import Path
import re
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from leo_manipulation.pick_place_flow import run_pick, run_place


def transform(xyz, rotation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = xyz
    return matrix


class Planner:
    """Fit the midpoint of the open fingers, with a downward approach."""
    def __init__(self, root, names):
        robot = ET.parse(root / 'arm.urdf').getroot()
        self.names = names
        self.links = []
        joints = {joint.get('name'): joint for joint in robot.findall('joint')}
        self.limits = np.array([
            [float(joints[name].find('limit').get(key)) for name in names[:6]]
            for key in ('lower', 'upper')
        ])
        for joint in joints.values():
            parent = joint.find('parent').get('link')
            if parent == 'world':
                continue  # Solve in the mechanical arm's base frame.
            child = joint.find('child').get('link')
            origin = joint.find('origin')
            xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
            rpy = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
            axis = joint.find('axis')
            self.links.append((joint.get('name'), parent, child,
                               transform(xyz, Rotation.from_euler('xyz', rpy).as_matrix()),
                               None if axis is None else np.fromstring(axis.get('xyz'), sep=' ')))
        self.pad_centres = [
            np.r_[np.fromstring(robot.find(f"./link[@name='{side}']/collision/origin").get('xyz'), sep=' '), 1.]
            for side in ('gripper_left1', 'gripper_right1')
        ]
        self.seeds = json.loads((root / 'pick_place_poses.json').read_text())

    def solve(self, target, seed_key, azimuth, seed_azimuth=0.):
        lateral = np.array([-math.sin(azimuth), math.cos(azimuth), 0.])
        def residual(q):
            angles = dict(zip(self.names, [*q, .1, .1, -.1, -.1, -.1, .1]))
            links = {'g_base': np.eye(4)}
            pending = self.links[:]
            while pending:
                for item in pending[:]:
                    name, parent, child, origin, axis = item
                    if parent not in links:
                        continue
                    pose = links[parent] @ origin
                    if name in angles:
                        pose = pose @ transform(np.zeros(3), Rotation.from_rotvec(axis * angles[name]).as_matrix())
                    links[child] = pose
                    pending.remove(item)
            left, right = [(links[name] @ centre)[:3] for name, centre in zip(
                ('gripper_left1', 'gripper_right1'), self.pad_centres)]
            closing = left - right
            return np.r_[10 * ((left + right) / 2 - target),
                         links['gripper_base'][:3, 1] + [0., 0., 1.],
                         closing / np.linalg.norm(closing) - lateral]

        seed = np.array(self.seeds[seed_key])
        seed[0] += azimuth - seed_azimuth
        low, high = self.limits
        answer = least_squares(residual, np.clip(seed, low+.021, high-.021),
                               bounds=(low+.02, high-.02), max_nfev=100)
        if np.linalg.norm(answer.fun[:3]) > .025 or np.linalg.norm(answer.fun[3:]) > .05:
            raise ValueError(f'Unreachable downward pose: {target.tolist()}')
        return answer.x

    def pick(self, point):
        yaw = math.atan2(point[1], point[0])
        radial = np.array([math.cos(yaw), math.sin(yaw), 0.])
        return {
            'above': self.solve(point + [0., 0., .065], 'above', yaw),
            'grasp': self.solve(point + [0., 0., .002], 'grasp', yaw),
            'lift': self.solve(point - .03 * radial + [0., 0., .085], 'lift', yaw),
        }

    def place(self, point):
        yaw = math.atan2(point[1], point[0])
        radial = np.array([math.cos(yaw), math.sin(yaw), 0.])
        return {
            'transfer': self.solve(point - .04 * radial + [0., 0., .12], 'transfer', yaw, math.pi/2),
            'release': self.solve(point - .01 * radial + [0., 0., .08], 'release', yaw, math.pi/2),
            'home': np.zeros(6),
        }


class CoordinateArm(Node):
    def __init__(self):
        super().__init__('coordinate_arm')
        root = Path(get_package_share_directory('leo_arm_gazebo'))
        self.names = json.loads((root / 'joints.json').read_text())
        self.planner = Planner(root, self.names)
        robot = ET.parse(root / 'arm.urdf')
        self.base_offset = np.fromstring(robot.find("./joint[@name='lab_mount']/origin").get('xyz'), sep=' ')
        self.feedback = {}
        self.sim_time = 0.
        self.feedback_wall = -math.inf
        self.pending = None
        self.state = 'idle'
        self.create_subscription(JointState, '/arm_sim/joint_states', self.update, 10)
        self.commands = [self.create_publisher(Float64, f'/arm_sim/{name}/target', 10)
                         for name in self.names]
        self.results = self.create_publisher(String, '/arm_sim/result', 10)
        self.create_subscription(PointStamped, '/arm_sim/pick', lambda msg: self.request('pick', msg), 10)
        self.create_subscription(PointStamped, '/arm_sim/place', lambda msg: self.request('place', msg), 10)

    def result(self, operation, ok, message):
        data = json.dumps(dict(operation=operation, ok=ok, state=self.state, message=message))
        self.get_logger().info(data)
        self.results.publish(String(data=data))

    def request(self, operation, msg):
        expected = 'idle' if operation == 'pick' else 'holding'
        if self.pending is not None or self.state != expected:
            self.result(operation, False, f'Requires state {expected}')
            return
        point = np.array([msg.point.x, msg.point.y, msg.point.z])
        if msg.header.frame_id != 'g_base' or not np.all(np.isfinite(point)):
            self.result(operation, False, 'Expected a finite point in g_base, metres')
            return
        self.pending = operation, point

    def update(self, msg):
        self.sim_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.feedback = dict(zip(msg.name, msg.position))
        self.feedback_wall = time.monotonic()

    def block(self):
        data = subprocess.check_output(
            ['gz', 'topic', '-e', '-t', '/world/arm_lab/pose/info', '-n', '1'],
            text=True, timeout=5)
        match = re.search(r'name: "red_block"[^}]*?position \{([^}]+)\}', data, re.S)
        if not match:
            raise RuntimeError('No test block in Gazebo')
        values = dict(re.findall(r'([xyz]):\s*([-+\d.eE]+)', match[1]))
        return np.array([float(values.get(key, 0.)) for key in 'xyz']) - self.base_offset

    def phase(self, label, goal, gripper_open):
        timing = {'above': (3.2, .75), 'descend': (3., 1.), 'close': (1., 1.),
                  'lift': (3., 1.), 'transfer over bin': (5., 1.),
                  'lower over bin': (2., 1.), 'release': (1., 1.),
                  'retract above bin': (2., 1.), 'return home': (4.5, .75)}
        seconds, settle = timing[label]
        axes = self.names[:6]
        origin = np.array([self.feedback[name] for name in axes])
        g = .1 if gripper_open else -.49
        start = self.sim_time
        deadline = time.monotonic() + max(15., seconds * 6)
        while time.monotonic() < deadline:
            elapsed = self.sim_time - start
            t = min(max(elapsed / seconds, 0.), 1.)
            position = origin + (goal - origin) * (t*t*(3-2*t))
            for pub, value in zip(self.commands, [*position, g, g, -g, -g, -g, g]):
                pub.publish(Float64(data=float(value)))
            rclpy.spin_once(self, timeout_sec=.025)
            time.sleep(.01)
            if time.monotonic() - self.feedback_wall > 2:
                raise RuntimeError(f'{label}: lost Gazebo joint feedback')
            error = max(abs(self.feedback[name] - value) for name, value in zip(axes, goal))
            if elapsed >= seconds + settle and error <= .10:
                self.get_logger().info(f'{label}: arrived (max error {error:.3f} rad)')
                return
        raise RuntimeError(f'{label}: trajectory timeout')

    def pick(self, point):
        poses = self.planner.pick(point)
        initial = self.block()
        if np.linalg.norm(initial - point) > .02:
            raise ValueError('No test block at the requested position')
        self.state = 'picking'
        def verify_lift():
            time.sleep(1)
            if self.block()[2] - initial[2] <= .04:
                raise RuntimeError('Block did not stay lifted')
        run_pick(lambda label, key, opened: self.phase(label, poses[key], opened),
                 verify_lift=verify_lift)
        self.state = 'holding'

    def place(self, point):
        poses = self.planner.place(point)
        self.state = 'placing'
        def verify_above_bin():
            actual = self.block()
            if max(abs(actual[:2] - point[:2])) > .035 or actual[2] < point[2] + .01:
                raise RuntimeError('Block is not held above the requested opening')
        run_place(lambda label, key, opened: self.phase(label, poses[key], opened),
                  verify_above_bin=verify_above_bin)
        final = self.block()
        time.sleep(1)
        settled = self.block()
        if (max(abs(settled[:2] - point[:2])) >= .04
                or not .04 < point[2] - settled[2] < .075
                or max(abs(final - settled)) >= .005):
            raise RuntimeError(f'Block did not settle in the requested bin: {settled.tolist()}')
        self.state = 'idle'

    def serve(self):
        self.get_logger().info('Ready: /arm_sim/pick and /arm_sim/place (PointStamped, g_base)')
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=.1)
            if self.pending is None:
                continue
            operation, point = self.pending
            self.pending = None
            try:
                if not all(name in self.feedback for name in self.names) or time.monotonic() - self.feedback_wall > 2:
                    raise ValueError('No fresh complete joint feedback')
                getattr(self, operation)(point)
            except (ValueError, RuntimeError, subprocess.SubprocessError) as exc:
                if self.state in ('picking', 'placing'):
                    self.state = 'fault'
                self.result(operation, False, str(exc))
            else:
                self.result(operation, True, 'Block held' if operation == 'pick' else 'Block placed')


def main():
    rclpy.init()
    arm = CoordinateArm()
    try:
        arm.serve()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        arm.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
