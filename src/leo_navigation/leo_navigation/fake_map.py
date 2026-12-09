import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from nav_msgs.msg import OccupancyGrid


class FakeMap(Node):

    def __init__(self):

        super().__init__('fake_map')

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.publisher = self.create_publisher(
            OccupancyGrid,
            '/map',
            map_qos
        )

        self.timer = self.create_timer(
            1.0,
            self.publish_map
        )

        self.get_logger().info(
            'Fake Map started.'
        )

    def publish_map(self):

        msg = OccupancyGrid()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'

        # Map dimensions
        width = 30
        height = 20
        resolution = 0.2

        msg.info.width = width
        msg.info.height = height
        msg.info.resolution = resolution

        msg.info.origin.position.x = 0.0
        msg.info.origin.position.y = 0.0
        msg.info.origin.orientation.w = 1.0

        # Initially, the entire map is unknown
        grid = [-1] * (width * height)

        # Create a rectangular explored area
        for y in range(3, 17):
            for x in range(4, 24):

                index = y * width + x
                grid[index] = 0

        # Add an obstacle inside the explored area
        for y in range(8, 11):
            for x in range(12, 15):

                index = y * width + x
                grid[index] = 100

        msg.data = grid

        self.publisher.publish(msg)

        self.get_logger().info(
            'Publishing simulated 30x20 occupancy grid.'
        )


def main(args=None):

    rclpy.init(args=args)

    node = FakeMap()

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