import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger


class ExplorationManager(Node):

    def __init__(self):
        super().__init__('exploration_manager')

        # Offline test parameters
        self.declare_parameter('simulated_duration', 3.0)
        self.declare_parameter('simulate_failure_every', 0)
        self.declare_parameter('candidate_max_age', 3.0)

        self.simulated_duration = float(
            self.get_parameter('simulated_duration').value
        )

        self.simulate_failure_every = int(
            self.get_parameter('simulate_failure_every').value
        )

        self.candidate_max_age = float(
            self.get_parameter('candidate_max_age').value
        )

        if (
            self.simulated_duration <= 0.0
            or self.simulate_failure_every < 0
            or self.candidate_max_age <= 0.0
        ):
            raise ValueError('Invalid exploration parameters.')

        # State machine
        self.state = 'IDLE'

        # Latest proposed exploration goal
        self.latest_candidate = None
        self.latest_candidate_time = None

        # Currently active simulated goal
        self.active_goal = None
        self.active_goal_key = None
        self.goal_start_time = None

        # Explored and failed locations
        self.completed_goals = set()
        self.failed_goals = set()

        self.goal_count = 0

        # Receive candidate goals
        self.goal_subscriber = self.create_subscription(
            PoseStamped,
            '/exploration/goal_candidate',
            self.goal_callback,
            10
        )

        # Publish approved exploration goals
        self.selected_goal_publisher = self.create_publisher(
            PoseStamped,
            '/exploration/selected_goal',
            10
        )

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.status_publisher = self.create_publisher(
            String,
            '/exploration/status',
            status_qos
        )

        # Publish completed and failed exploration goals.
        self.blocked_goals_publisher = self.create_publisher(
            String,
            '/exploration/blocked_goals',
            status_qos
        )

        # Pause, resume and reset services
        self.pause_service = self.create_service(
            Trigger,
            '/exploration/pause',
            self.pause_callback
        )

        self.resume_service = self.create_service(
            Trigger,
            '/exploration/resume',
            self.resume_callback
        )

        self.reset_service = self.create_service(
            Trigger,
            '/exploration/reset',
            self.reset_callback
        )

        # Periodically update the state machine
        self.timer = self.create_timer(
            0.2,
            self.update
        )

        self.publish_status()
        self.publish_blocked_goals()

        self.get_logger().info(
            'Exploration Manager started in SIMULATION mode.'
        )

    @staticmethod
    def goal_key(goal):
        """
        Identify an exploration location at 10 cm resolution.
        Orientation is not included for this initial test.
        """
        return (
            round(goal.pose.position.x, 1),
            round(goal.pose.position.y, 1)
        )

    @staticmethod
    def valid_goal(goal):

        if goal.header.frame_id != 'map':
            return False

        p = goal.pose.position
        q = goal.pose.orientation

        values = (
            p.x, p.y, p.z,
            q.x, q.y, q.z, q.w
        )

        if not all(math.isfinite(value) for value in values):
            return False

        norm = math.sqrt(
            q.x**2 + q.y**2 + q.z**2 + q.w**2
        )

        return abs(norm - 1.0) < 0.01

    def publish_blocked_goals(self):
        """Publish completed and failed exploration locations."""

        data = {
            'completed': [
                list(goal)
                for goal in sorted(self.completed_goals)
            ],
            'failed': [
                list(goal)
                for goal in sorted(self.failed_goals)
            ]
        }

        message = String()
        message.data = json.dumps(data)

        self.blocked_goals_publisher.publish(message)

        self.get_logger().info(
            f'Blocked goals updated: '
            f'{len(self.completed_goals)} completed, '
            f'{len(self.failed_goals)} failed'
        )

    def publish_status(self):

        message = String()
        message.data = self.state

        self.status_publisher.publish(message)

    def change_state(self, new_state):

        if self.state == new_state:
            return

        self.state = new_state
        self.publish_status()

        self.get_logger().info(
            f'Exploration state: {new_state}'
        )

    def goal_callback(self, msg):

        if not self.valid_goal(msg):
            self.get_logger().warn(
                'Ignoring invalid exploration candidate.'
            )
            return

        self.latest_candidate = msg
        self.latest_candidate_time = time.monotonic()

    def clear_active_goal(self):

        self.active_goal = None
        self.active_goal_key = None
        self.goal_start_time = None

    def start_goal(self, goal):

        self.active_goal = goal
        self.active_goal_key = self.goal_key(goal)
        self.goal_start_time = time.monotonic()

        self.goal_count += 1

        self.selected_goal_publisher.publish(goal)

        self.change_state('NAVIGATING')

        x, y = self.active_goal_key

        self.get_logger().info(
            f'[SIMULATION] Starting goal #{self.goal_count}: '
            f'({x:.1f}, {y:.1f})'
        )

    def finish_goal(self, succeeded):

        key = self.active_goal_key

        if key is None:
            return

        if succeeded:

            self.completed_goals.add(key)

            self.get_logger().info(
                f'[SIMULATION] Goal succeeded: {key}'
            )

        else:

            self.failed_goals.add(key)

            self.get_logger().warn(
                f'[SIMULATION] Goal failed: {key}'
            )

        self.clear_active_goal()

        # Notify the selector about completed/failed goals.
        self.publish_blocked_goals()

        self.change_state('IDLE')

    def update(self):

        # Paused state does not dispatch exploration goals
        if self.state == 'PAUSED':
            return

        # Simulate the outcome of an active navigation goal
        if self.state == 'NAVIGATING':

            if self.goal_start_time is None:
                self.get_logger().error(
                    'Active goal has no start time.'
                )
                self.clear_active_goal()
                self.change_state('IDLE')
                return

            elapsed = (
                time.monotonic() - self.goal_start_time
            )

            if elapsed < self.simulated_duration:
                return

            should_fail = (
                self.simulate_failure_every > 0
                and self.goal_count
                % self.simulate_failure_every == 0
            )

            self.finish_goal(
                succeeded=not should_fail
            )

            return

        # Waiting for a candidate
        if self.state != 'IDLE':
            return

        if self.latest_candidate is None:
            return

        if self.latest_candidate_time is None:
            return

        age = (
            time.monotonic() - self.latest_candidate_time
        )

        if age > self.candidate_max_age:
            return

        key = self.goal_key(self.latest_candidate)

        # Do not revisit completed or failed locations
        if key in self.completed_goals:
            return

        if key in self.failed_goals:
            return

        self.start_goal(self.latest_candidate)

    def pause_callback(self, request, response):

        if self.state == 'PAUSED':
            response.success = True
            response.message = 'Already paused.'
            return response

        # Only the simulated task is cleared here.
        # This does NOT cancel a real Nav2 action.
        self.clear_active_goal()
        self.change_state('PAUSED')

        response.success = True
        response.message = 'Simulated exploration paused.'

        return response

    def resume_callback(self, request, response):

        if self.state != 'PAUSED':
            response.success = False
            response.message = 'Exploration is not paused.'
            return response

        # Require a fresh candidate after resuming.
        self.latest_candidate = None
        self.latest_candidate_time = None

        self.change_state('IDLE')

        response.success = True
        response.message = 'Exploration resumed.'

        return response

    def reset_callback(self, request, response):

        if self.state == 'NAVIGATING':

            response.success = False
            response.message = (
                'Pause exploration before resetting.'
            )
            return response

        self.completed_goals.clear()
        self.failed_goals.clear()
        self.publish_blocked_goals()

        self.latest_candidate = None
        self.latest_candidate_time = None

        self.clear_active_goal()
        self.goal_count = 0

        self.change_state('IDLE')
        self.publish_status()

        response.success = True
        response.message = 'Exploration state reset.'

        return response


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:
        node = ExplorationManager()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()