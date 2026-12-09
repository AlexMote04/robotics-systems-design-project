import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan


class LidarProcessor(Node):

    def __init__(self):

        super().__init__('lidar_processor')

        # Distance threshold for preliminary obstacle detection
        # This is a test parameter, not a validated safe stopping distance.
        self.obstacle_threshold = 0.6

        # Latest detected distances
        self.front_distance = None
        self.left_distance = None
        self.right_distance = None

        # Indicates whether we have received a scan
        self.scan_received = False

        self.declare_parameter('angle_offset_deg', 180.0)

        self.angle_offset = math.radians(
            float(self.get_parameter('angle_offset_deg').value)
        )

        # Subscribe to RPLIDAR A2 LaserScan data
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        # Print sensor status once per second
        self.timer = self.create_timer(
            1.0,
            self.print_status
        )

        self.get_logger().info(
            'Lidar Processor started. Waiting for /scan...'
        )

    def scan_callback(self, msg):

        self.scan_received = True

        # Collect valid distances in each sector
        front_ranges = []
        left_ranges = []
        right_ranges = []

        for i, distance in enumerate(msg.ranges):

            # Ignore invalid measurements
            if not math.isfinite(distance):
                continue

            if distance < msg.range_min:
                continue

            if distance > msg.range_max:
                continue

            # Calculate the corresponding scan angle
            angle = msg.angle_min + i * msg.angle_increment

            # Rotate the scan angle by 180 degrees
            # to align with the robot's forward direction
            angle += self.angle_offset

            # Normalize angle to [-pi, pi]
            angle = math.atan2(
                math.sin(angle),
                math.cos(angle)
            )

            angle_deg = math.degrees(angle)

            # Front: -30 to +30 degrees
            if -30 <= angle_deg <= 30:
                front_ranges.append(distance)

            # Left: +30 to +110 degrees
            elif 30 < angle_deg <= 110:
                left_ranges.append(distance)

            # Right: -110 to -30 degrees
            elif -110 <= angle_deg < -30:
                right_ranges.append(distance)

        # Minimum distance to an obstacle in each sector
        self.front_distance = (
            min(front_ranges) if front_ranges else None
        )

        self.left_distance = (
            min(left_ranges) if left_ranges else None
        )

        self.right_distance = (
            min(right_ranges) if right_ranges else None
        )

    def print_status(self):

        if not self.scan_received:
            self.get_logger().warn(
                'No LaserScan data received recently.'
            )
            return

        self.scan_received = False

        def get_status(distance):

            if distance is None:
                return 'UNKNOWN'

            if distance < self.obstacle_threshold:
                return 'OBSTACLE'

            return 'CLEAR'

        front_status = get_status(self.front_distance)
        left_status = get_status(self.left_distance)
        right_status = get_status(self.right_distance)

        self.get_logger().info(
            f'Front: {self.format_distance(self.front_distance)} m '
            f'[{front_status}] | '
            f'Left: {self.format_distance(self.left_distance)} m '
            f'[{left_status}] | '
            f'Right: {self.format_distance(self.right_distance)} m '
            f'[{right_status}]'
    )

    @staticmethod
    def format_distance(distance):

        if distance is None:
            return 'N/A'

        return f'{distance:.2f}'


def main(args=None):

    rclpy.init(args=args)

    node = LidarProcessor()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()