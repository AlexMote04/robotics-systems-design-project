from collections import deque

import rclpy
import math
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker


class FrontierExplorer(Node):

    def __init__(self):
        super().__init__('frontier_explorer')

        # Suitable for receiving latched SLAM map data
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.map_subscriber = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos
        )

        # Publish frontier points for RViz2
        self.marker_publisher = self.create_publisher(
            Marker,
            '/frontier_markers',
            10
        )

        self.get_logger().info(
            'Frontier Explorer started. Waiting for /map...'
        )

    @staticmethod
    def get_neighbors(x, y, width, height):
        """Return valid 4-connected neighboring cells."""

        neighbors = [
            (x - 1, y),
            (x + 1, y),
            (x, y - 1),
            (x, y + 1)
        ]

        return [
            (nx, ny)
            for nx, ny in neighbors
            if 0 <= nx < width and 0 <= ny < height
        ]

    def find_frontiers(self, grid, width, height):
        """Find free cells adjacent to unknown cells."""

        frontier_cells = set()

        for y in range(height):
            for x in range(width):

                index = y * width + x
                value = grid[index]

                # Only use confirmed free cells
                if value != 0:
                    continue

                neighbors = self.get_neighbors(
                    x, y, width, height
                )

                for nx, ny in neighbors:

                    neighbor_index = ny * width + nx

                    if grid[neighbor_index] == -1:
                        frontier_cells.add((x, y))
                        break

        return frontier_cells

    def cluster_frontiers(self, frontier_cells, width, height):
        """Group neighboring frontier cells into clusters."""

        unvisited = set(frontier_cells)
        clusters = []

        while unvisited:

            start = unvisited.pop()
            queue = deque([start])
            cluster = [start]

            while queue:

                x, y = queue.popleft()

                for neighbor in self.get_neighbors(
                    x, y, width, height
                ):

                    if neighbor in unvisited:

                        unvisited.remove(neighbor)
                        queue.append(neighbor)
                        cluster.append(neighbor)

            clusters.append(cluster)

        return clusters

    def map_callback(self, msg):

        width = msg.info.width
        height = msg.info.height

        if width == 0 or height == 0:
            self.get_logger().warn('Empty map received.')
            return

        if len(msg.data) != width * height:
            self.get_logger().warn('Invalid map data size.')
            return

        frontier_cells = self.find_frontiers(
            msg.data,
            width,
            height
        )

        clusters = self.cluster_frontiers(
            frontier_cells,
            width,
            height
        )

        # Publish frontiers for RViz
        marker = Marker()

        marker.header = msg.header
        marker.ns = 'frontiers'
        marker.id = 0

        marker.type = Marker.POINTS
        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        marker.scale.x = msg.info.resolution
        marker.scale.y = msg.info.resolution

        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        resolution = msg.info.resolution
        origin = msg.info.origin

        # Handle map origin orientation
        q = origin.orientation

        sin_yaw = 2.0 * (
            q.w * q.z + q.x * q.y
        )

        cos_yaw = 1.0 - 2.0 * (
            q.y * q.y + q.z * q.z
        )

        import math

        yaw = math.atan2(sin_yaw, cos_yaw)

        for x, y in frontier_cells:

            local_x = (x + 0.5) * resolution
            local_y = (y + 0.5) * resolution

            point = Point()

            point.x = (
                origin.position.x
                + math.cos(yaw) * local_x
                - math.sin(yaw) * local_y
            )

            point.y = (
                origin.position.y
                + math.sin(yaw) * local_x
                + math.cos(yaw) * local_y
            )

            point.z = 0.05

            marker.points.append(point)

        self.marker_publisher.publish(marker)

        self.get_logger().info(
            f'Map received: {width}x{height} | '
            f'Frontier cells: {len(frontier_cells)} | '
            f'Clusters: {len(clusters)}'
        )


def main(args=None):

    rclpy.init(args=args)

    node = FrontierExplorer()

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