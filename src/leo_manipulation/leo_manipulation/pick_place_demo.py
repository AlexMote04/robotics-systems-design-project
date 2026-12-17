
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class PickPlaceDemo(Node):
    def __init__(self):
        super().__init__('pick_place_demo')

        self.publisher = self.create_publisher(
            JointState, '/joint_states', 10
        )

        self.joint_names = [
            'joint2_to_joint1',
            'joint3_to_joint2',
            'joint4_to_joint3',
            'joint5_to_joint4',
            'joint6output_to_joint6',
            'gripper_controller'
        ]

        self.joint_names.insert(4, 'joint6_to_joint5')

        # 这里的姿态只是 RViz2 离线演示值，单位为 rad
        # gripper_controller: 第七个值
        self.steps = [
            ('Home',       [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            ('Pre-grasp',  [0.0, -0.2, 0.3, 0.0, 0.0, 0.0, -0.5]),
            ('Approach',   [0.0, -0.4, 0.5, 0.0, 0.0, 0.0, -0.5]),
            ('Close',      [0.0, -0.4, 0.5, 0.0, 0.0, 0.0, 0.1]),
            ('Lift',       [0.0, -0.1, 0.2, 0.0, 0.0, 0.0, 0.1]),
            ('Place',      [0.5, -0.2, 0.3, 0.0, 0.0, 0.0, 0.1]),
            ('Release',    [0.5, -0.2, 0.3, 0.0, 0.0, 0.0, -0.5]),
            ('Return',     [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        ]

        self.current = [0.0] * 7
        self.step_index = 0
        self.progress = 0.0
        self.duration = 2.0
        self.dt = 0.05
        self.start = self.current.copy()

        self.timer = self.create_timer(self.dt, self.update)
        self.get_logger().info('Pick and Place demo started')

    def update(self):
        name, target = self.steps[self.step_index]

        self.progress = min(
            self.progress + self.dt / self.duration, 1.0
        )

        # Smoothstep interpolation
        s = self.progress
        s = s * s * (3.0 - 2.0 * s)

        positions = [
            a + (b - a) * s
            for a, b in zip(self.start, target)
        ]

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = positions
        self.publisher.publish(msg)

        if self.progress >= 1.0:
            self.get_logger().info(f'Completed: {name}')
            self.current = target.copy()
            self.start = self.current.copy()
            self.progress = 0.0
            self.step_index = (self.step_index + 1) % len(self.steps)


def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceDemo()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
