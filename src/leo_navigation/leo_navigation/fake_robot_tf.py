import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class FakeRobotTF(Node):

    def __init__(self):

        super().__init__('fake_robot_tf')

        # Publish simulated dynamic transforms
        self.tf_broadcaster = TransformBroadcaster(self)

        # Two test positions in the fake occupancy grid
        self.positions = [
            (1.5, 1.5),
            (3.5, 2.5),
        ]

        self.current_index = 0

        # Change position every 8 seconds
        self.switch_interval = 8.0

        self.start_time = (
            self.get_clock().now().nanoseconds / 1e9
        )

        # Broadcast TF at 10 Hz
        self.timer = self.create_timer(
            0.1,
            self.publish_transform
        )

        self.last_logged_index = None

        self.get_logger().info(
            'Fake Robot TF started.'
        )

    def publish_transform(self):

        now = self.get_clock().now()
        elapsed = (
            now.nanoseconds / 1e9
        ) - self.start_time

        index = int(
            elapsed // self.switch_interval
        ) % len(self.positions)

        x, y = self.positions[index]

        transform = TransformStamped()

        transform.header.stamp = now.to_msg()
        transform.header.frame_id = 'map'

        transform.child_frame_id = 'base_link'

        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = 0.0

        # Robot orientation: yaw = 0
        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = 0.0
        transform.transform.rotation.w = 1.0

        self.tf_broadcaster.sendTransform(transform)

        if index != self.last_logged_index:

            self.get_logger().info(
                f'Simulated robot position: '
                f'x={x:.2f}, y={y:.2f}'
            )

            self.last_logged_index = index


def main(args=None):

    rclpy.init(args=args)

    node = FakeRobotTF()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()