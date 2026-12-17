import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan


class FakeLidar(Node):

    def __init__(self):

        super().__init__('fake_lidar')

        # Publish simulated LaserScan messages
        self.publisher = self.create_publisher(
            LaserScan,
            '/scan',
            qos_profile_sensor_data
        )

        # Publish at 5 Hz
        self.timer = self.create_timer(
            0.2,
            self.publish_scan
        )

        # Current test scenario
        self.scenario = 0

        # Count published messages
        self.counter = 0

        self.get_logger().info(
            'Fake LiDAR started.'
        )

    def publish_scan(self):

        msg = LaserScan()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser_frame'

        # Simulated 360-degree scan
        msg.angle_min = -math.pi
        msg.angle_increment = math.radians(1.0)
        msg.angle_max = math.pi

        msg.range_min = 0.15
        msg.range_max = 12.0

        msg.scan_time = 0.2
        msg.time_increment = 0.2 / 361

        # 361 measurements from -180 to +180 degrees
        msg.ranges = [5.0] * 361

        # Change scenario every 5 seconds
        self.scenario = (self.counter // 25) % 3

        if self.scenario == 0:

            # Scenario 1: obstacle ahead at 0.4 m
            for i in range(160, 201):
                msg.ranges[i] = 0.4

            scenario_name = 'FRONT OBSTACLE'

        elif self.scenario == 1:

            # Scenario 2: front clearance of 2.0 m
            for i in range(160, 201):
                msg.ranges[i] = 2.0

            scenario_name = 'FRONT CLEAR'

        else:

            # Scenario 3: invalid front measurements
            for i in range(150, 211):
                msg.ranges[i] = float('nan')

            scenario_name = 'FRONT UNKNOWN'

        self.publisher.publish(msg)

        # Log once each second
        if self.counter % 5 == 0:

            self.get_logger().info(
                f'Scenario {self.scenario + 1}: {scenario_name}'
            )

        self.counter += 1


def main(args=None):

    rclpy.init(args=args)

    node = FakeLidar()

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