import json
import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker


class FrontierGoalSelector(Node):

    def __init__(self):
        super().__init__('frontier_goal_selector')

        # Robot coordinate frame
        self.declare_parameter('robot_base_frame', 'base_link')

        self.robot_base_frame = str(
            self.get_parameter('robot_base_frame').value
        )

        # TF2 listener
        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Testing parameters, not final robot safety parameters.
        self.declare_parameter('free_threshold', 20)
        self.declare_parameter('safety_radius', 0.2)
        self.declare_parameter('approach_distance', 0.6)
        self.declare_parameter('min_goal_distance', 0.6)
        # Exclusion radius around previously handled goals.
        self.declare_parameter('blocked_goal_radius', 0.45)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos
        )

        # Previously completed or failed exploration locations.
        self.completed_goals = set()
        self.failed_goals = set()

        blocked_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.blocked_goals_sub = self.create_subscription(
            String,
            '/exploration/blocked_goals',
            self.blocked_goals_callback,
            blocked_qos
        )

        self.goal_pub = self.create_publisher(
            PoseStamped,
            '/exploration/goal_candidate',
            10
        )

        self.marker_pub = self.create_publisher(
            Marker,
            '/exploration/goal_marker',
            10
        )

        self.get_logger().info(
            'Frontier Goal Selector started. Waiting for /map...'
        )

    def blocked_goals_callback(self, msg):
        """Receive completed/failed exploration locations."""

        try:
            data = json.loads(msg.data)

            completed = data.get('completed', [])
            failed = data.get('failed', [])

            if not isinstance(completed, list):
               raise ValueError('completed must be a list')

            if not isinstance(failed, list):
                raise ValueError('failed must be a list')

            def parse_goals(items):
                parsed = set()

                for item in items:
                    if not isinstance(item, (list, tuple)):
                        raise ValueError('Invalid goal entry')

                    if len(item) != 2:
                        raise ValueError('Goal must contain x and y')

                    x = float(item[0])
                    y = float(item[1])

                    if not math.isfinite(x) or not math.isfinite(y):
                        raise ValueError('Non-finite goal coordinates')

                    parsed.add((x, y))

                return parsed

            new_completed = parse_goals(completed)
            new_failed = parse_goals(failed)

        except (ValueError, TypeError, KeyError) as error:
            self.get_logger().warn(
                f'Invalid blocked goals message: {error}'
            )
            return

        self.completed_goals = new_completed
        self.failed_goals = new_failed

        self.get_logger().info(
            f'Received blocked goals: '
            f'{len(self.completed_goals)} completed, '
            f'{len(self.failed_goals)} failed'
        )

    def is_blocked_goal(self, world_x, world_y, radius):
        """Check whether a candidate is near a handled goal."""

        blocked_locations = (
            self.completed_goals | self.failed_goals
        )

        for blocked_x, blocked_y in blocked_locations:

            distance = math.hypot(
                world_x - blocked_x,
                world_y - blocked_y
            )

            if distance <= radius:
                return True

        return False

    @staticmethod
    def neighbors(x, y, width, height):
        """Four-connected grid neighbors."""

        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx = x + dx
            ny = y + dy

            if 0 <= nx < width and 0 <= ny < height:
                yield nx, ny

    @staticmethod
    def map_yaw(origin):
        """Extract planar yaw from the map origin quaternion."""

        q = origin.orientation

        sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)

        return math.atan2(sin_yaw, cos_yaw)

    @staticmethod
    def grid_to_world(x, y, origin, resolution, yaw):
        """Convert a grid cell centre to map coordinates."""

        local_x = (x + 0.5) * resolution
        local_y = (y + 0.5) * resolution

        world_x = (
            origin.position.x
            + math.cos(yaw) * local_x
            - math.sin(yaw) * local_y
        )

        world_y = (
            origin.position.y
            + math.sin(yaw) * local_x
            + math.cos(yaw) * local_y
        )

        return world_x, world_y

    @staticmethod
    def world_to_grid(x, y, origin, resolution, yaw):
        """Convert a map position to grid indices."""

        dx = x - origin.position.x
        dy = y - origin.position.y

        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy

        gx = math.floor(local_x / resolution)
        gy = math.floor(local_y / resolution)

        return gx, gy

    def get_frontiers(self, grid, width, height, free_threshold):
        """Find free cells adjacent to unknown cells."""

        frontiers = set()

        for y in range(height):
            for x in range(width):

                value = grid[y * width + x]

                if not (0 <= value <= free_threshold):
                    continue

                for nx, ny in self.neighbors(x, y, width, height):
                    if grid[ny * width + nx] == -1:
                        frontiers.add((x, y))
                        break

        return frontiers

    def is_safe(
        self, x, y, grid, width, height,
        clearance_cells, free_threshold
    ):
        """
        Require a free cell and sufficient clearance from
        occupied, unknown, and out-of-map cells.
        """

        radius_sq = clearance_cells * clearance_cells

        for dy in range(-clearance_cells, clearance_cells + 1):
            for dx in range(-clearance_cells, clearance_cells + 1):

                if dx * dx + dy * dy > radius_sq:
                    continue

                nx = x + dx
                ny = y + dy

                if not (0 <= nx < width and 0 <= ny < height):
                    return False

                value = grid[ny * width + nx]

                if not (0 <= value <= free_threshold):
                    return False

        return True

    def clear_marker(self, header):
        marker = Marker()
        marker.header = header
        marker.ns = 'exploration_goal'
        marker.id = 0
        marker.action = Marker.DELETE

        self.marker_pub.publish(marker)

    def publish_goal(self, header, x, y, yaw):

        goal = PoseStamped()
        goal.header = header

        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.position.z = 0.0

        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)

        self.goal_pub.publish(goal)

        marker = Marker()
        marker.header = header
        marker.ns = 'exploration_goal'
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD

        marker.pose = goal.pose

        marker.scale.x = 0.5
        marker.scale.y = 0.12
        marker.scale.z = 0.12

        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        self.marker_pub.publish(marker)

    def map_callback(self, msg):

        width = msg.info.width
        height = msg.info.height
        resolution = msg.info.resolution

        if width <= 0 or height <= 0 or resolution <= 0:
            self.get_logger().warn('Invalid map dimensions.')
            return

        grid = msg.data

        if len(grid) != width * height:
            self.get_logger().warn('Invalid map data length.')
            return

        origin = msg.info.origin
        yaw = self.map_yaw(origin)

        # Obtain robot position from TF2.
        try:
            transform = self.tf_buffer.lookup_transform(
                msg.header.frame_id,
                self.robot_base_frame,
                Time()
            )

        except TransformException as error:
            self.get_logger().warn(
                f'Cannot obtain robot pose from TF2: {error}'
            )
            self.clear_marker(msg.header)
            return

        robot_x = transform.transform.translation.x
        robot_y = transform.transform.translation.y

        self.get_logger().info(
            f'Robot TF position: '
            f'x={robot_x:.2f}, y={robot_y:.2f}'
        )

        free_threshold = int(
            self.get_parameter('free_threshold').value
        )

        safety_radius = float(
            self.get_parameter('safety_radius').value
        )

        approach_distance = float(
            self.get_parameter('approach_distance').value
        )

        min_goal_distance = float(
            self.get_parameter('min_goal_distance').value
        )

        blocked_goal_radius = float(
            self.get_parameter('blocked_goal_radius').value
        )

        if (
            not 0 <= free_threshold <= 100
            or safety_radius < 0
            or approach_distance <= 0
            or min_goal_distance < 0
            or blocked_goal_radius < 0
        ):
            self.get_logger().error('Invalid selection parameters.')
            self.clear_marker(msg.header)
            return

        robot_gx, robot_gy = self.world_to_grid(
            robot_x, robot_y, origin, resolution, yaw
        )

        if not (0 <= robot_gx < width and 0 <= robot_gy < height):
            self.get_logger().warn('Robot is outside the map.')
            self.clear_marker(msg.header)
            return

        clearance_cells = math.ceil(
            safety_radius / resolution
        )

        frontiers = self.get_frontiers(
            grid, width, height, free_threshold
        )

        if not frontiers:
            self.get_logger().warn('No frontiers found.')
            self.clear_marker(msg.header)
            return

        safe_cache = {}

        def safe(x, y):
            cell = (x, y)

            if cell not in safe_cache:
                safe_cache[cell] = self.is_safe(
                    x, y, grid, width, height,
                    clearance_cells, free_threshold
                )

            return safe_cache[cell]

        if not safe(robot_gx, robot_gy):
            self.get_logger().warn(
                'Simulated robot position is not safely traversable.'
            )
            self.clear_marker(msg.header)
            return

        # Compute distance to the nearest frontier using a grid BFS.
        frontier_distance = {}
        queue = deque()

        for cell in frontiers:
            frontier_distance[cell] = 0
            queue.append(cell)

        while queue:
            x, y = queue.popleft()
            distance = frontier_distance[(x, y)]

            for nx, ny in self.neighbors(x, y, width, height):
                if (nx, ny) not in frontier_distance:
                    frontier_distance[(nx, ny)] = distance + 1
                    queue.append((nx, ny))

        # Search all safely reachable cells from the robot.
        start = (robot_gx, robot_gy)
        queue = deque([(robot_gx, robot_gy, 0)])
        visited = {start}

        best_goal = None
        best_score = float('inf')

        while queue:

            x, y, steps = queue.popleft()

            distance_to_frontier = frontier_distance.get(
                (x, y), float('inf')
            ) * resolution

            distance_from_robot = math.hypot(
                (x - robot_gx) * resolution,
                (y - robot_gy) * resolution
            )

            # Candidate must be near a frontier, but not too close
            # to the simulated robot's current position.
            if (
                distance_to_frontier <= approach_distance
                and distance_from_robot >= min_goal_distance
            ):

                candidate_x, candidate_y = self.grid_to_world(
                    x,
                    y,
                    origin,
                    resolution,
                    yaw
                )

                # Reject locations near completed or failed goals.
                blocked = self.is_blocked_goal(
                    candidate_x,
                    candidate_y,
                    blocked_goal_radius
                )

                if not blocked:

                    # Prefer shorter reachable paths and frontier proximity.
                    score = (
                        steps * resolution
                        + 0.5 * distance_to_frontier
                    )

                    if score < best_score:
                        best_score = score
                        best_goal = (x, y)

            for nx, ny in self.neighbors(x, y, width, height):

                cell = (nx, ny)

                if cell in visited:
                    continue

                if not safe(nx, ny):
                    continue

                visited.add(cell)
                queue.append((nx, ny, steps + 1))

        if best_goal is None:
            self.get_logger().warn(
                'No reachable safe frontier approach point found.'
            )
            self.clear_marker(msg.header)
            return

        gx, gy = best_goal

        goal_x, goal_y = self.grid_to_world(
            gx, gy, origin, resolution, yaw
        )

        # Face toward the nearest frontier.
        nearest_frontier = min(
            frontiers,
            key=lambda cell: (
                (cell[0] - gx) ** 2
                + (cell[1] - gy) ** 2
            )
        )

        frontier_x, frontier_y = self.grid_to_world(
            nearest_frontier[0],
            nearest_frontier[1],
            origin,
            resolution,
            yaw
        )

        goal_yaw = math.atan2(
            frontier_y - goal_y,
            frontier_x - goal_x
        )

        self.publish_goal(
            msg.header,
            goal_x,
            goal_y,
            goal_yaw
        )

        self.get_logger().info(
            f'Frontiers: {len(frontiers)} | '
            f'Safe reachable cells: {len(visited)} | '
            f'Candidate goal: ({goal_x:.2f}, {goal_y:.2f})'
        )


def main(args=None):
    rclpy.init(args=args)

    node = FrontierGoalSelector()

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