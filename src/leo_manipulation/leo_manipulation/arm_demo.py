import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class ArmDemo(Node):
    def __init__(self):
        super().__init__('arm_demo')

        self.publisher = self.create_publisher(
            JointState,
            '/joint_states',
            10
        )

        self.joint_names = [
            'joint2_to_joint1',
            'joint3_to_joint2',
            'joint4_to_joint3',
            'joint5_to_joint4',
            'joint6_to_joint5',
            'joint6output_to_joint6',
            'gripper_controller'
        ]

        self.t = 0.0
        self.timer = self.create_timer(0.05, self.timer_callback)

    def timer_callback(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names

        angle = 0.3 * math.sin(self.t)

        msg.position = [
            0.3 * math.sin(self.t),
            0.2 * math.sin(self.t),
            0.2 * math.cos(self.t),
            0.0,
            0.0,
            0.0,
            0.0
        ]

        self.publisher.publish(msg)
        self.t += 0.05


def main(args=None):
    rclpy.init(args=args)
    node = ArmDemo()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()