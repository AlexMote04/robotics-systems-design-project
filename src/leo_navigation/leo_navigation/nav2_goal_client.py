import math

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

from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


class Nav2GoalClient(Node):

    def __init__(self):
        super().__init__('nav2_goal_client')

        # Safety: actual navigation is disabled by default.
        self.declare_parameter('enable_navigation', False)

        self.enable_navigation = bool(
            self.get_parameter('enable_navigation').value
        )

        self.last_goal_key = None
        self.busy = False
        self.goal_handle = None
        self.last_feedback_time = 0

        # Receive candidate goals from Frontier Goal Selector.
        self.goal_subscription = self.create_subscription(
            PoseStamped,
            '/exploration/selected_goal',
            self.goal_callback,
            10,
        )

        # Publish navigation status.
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.status_publisher = self.create_publisher(
            String,
            '/navigation/goal_status',
            status_qos,
        )

        # Nav2 NavigateToPose Action Client.
        self.action_client = ActionClient(
            self,
            NavigateToPose,
            '/navigate_to_pose',
        )

        # Cancellation interface for later task integration.
        self.cancel_service = self.create_service(
            Trigger,
            '/navigation/cancel_goal',
            self.cancel_callback,
        )

        mode = 'LIVE' if self.enable_navigation else 'DRY-RUN'

        self.get_logger().info(
            f'Nav2 Goal Client started. Mode: {mode}'
        )

        self.publish_status('IDLE')

    def publish_status(self, text):
        msg = String()
        msg.data = text
        self.status_publisher.publish(msg)

    @staticmethod
    def goal_key(msg):
        """
        Identify a goal by position and orientation.
        Small changes below the rounding resolution
        are treated as the same candidate.
        """
        p = msg.pose.position
        q = msg.pose.orientation

        return (
            round(p.x, 2),
            round(p.y, 2),
            round(q.x, 3),
            round(q.y, 3),
            round(q.z, 3),
            round(q.w, 3),
        )

    @staticmethod
    def valid_goal(msg):
        if msg.header.frame_id != 'map':
            return False

        p = msg.pose.position
        q = msg.pose.orientation

        values = [
            p.x, p.y, p.z,
            q.x, q.y, q.z, q.w,
        ]

        if not all(math.isfinite(value) for value in values):
            return False

        norm = math.sqrt(
            q.x * q.x
            + q.y * q.y
            + q.z * q.z
            + q.w * q.w
        )

        return abs(norm - 1.0) < 0.01

    def goal_callback(self, msg):

        if not self.valid_goal(msg):
            self.get_logger().warn(
                'Ignoring invalid goal or non-map frame.'
            )
            return

        key = self.goal_key(msg)

        # Avoid repeatedly sending the same goal.
        if key == self.last_goal_key:
            return

        # Do not overwrite an active navigation task.
        if self.busy:
            return

        if not self.enable_navigation:
            self.last_goal_key = key

            x = msg.pose.position.x
            y = msg.pose.position.y

            self.get_logger().info(
                f'[DRY-RUN] Candidate received: '
                f'x={x:.2f}, y={y:.2f}'
            )

            self.publish_status(
                f'PREVIEW x={x:.2f} y={y:.2f}'
            )
            return

        # LIVE mode: only send when the Action Server is ready.
        if not self.action_client.server_is_ready():
            self.get_logger().warn(
                'NavigateToPose Action Server is not ready.'
            )
            self.publish_status('SERVER_NOT_READY')
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = msg
        goal_msg.behavior_tree = ''

        self.busy = True
        self.last_goal_key = key
        self.goal_handle = None

        self.publish_status('SENDING_GOAL')

        self.get_logger().info(
            'Sending exploration goal to Nav2.'
        )

        try:
            future = self.action_client.send_goal_async(
                goal_msg,
                feedback_callback=self.feedback_callback,
            )
            future.add_done_callback(
                self.goal_response_callback
            )

        except Exception as error:
            self.busy = False
            self.publish_status('SEND_FAILED')
            self.get_logger().error(
                f'Failed to send goal: {error}'
            )

    def goal_response_callback(self, future):

        try:
            goal_handle = future.result()

        except Exception as error:
            self.busy = False
            self.publish_status('SEND_FAILED')
            self.get_logger().error(
                f'Goal response error: {error}'
            )
            return

        if not goal_handle.accepted:
            self.busy = False
            self.goal_handle = None
            self.publish_status('REJECTED')
            self.get_logger().warn(
                'Navigation goal rejected.'
            )
            return

        self.goal_handle = goal_handle

        self.publish_status('ACTIVE')
        self.get_logger().info(
            'Navigation goal accepted.'
        )

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            self.result_callback
        )

    def feedback_callback(self, feedback_msg):

        now = self.get_clock().now().nanoseconds

        # Limit feedback logging to once every 5 seconds.
        if now - self.last_feedback_time < 5_000_000_000:
            return

        self.last_feedback_time = now

        feedback = feedback_msg.feedback

        self.get_logger().info(
            f'Navigation feedback: '
            f'{feedback.distance_remaining:.2f} m remaining'
        )

    def result_callback(self, future):

        try:
            result = future.result()
            status = result.status

        except Exception as error:
            self.get_logger().error(
                f'Navigation result error: {error}'
            )
            self.publish_status('RESULT_ERROR')
            self.busy = False
            self.goal_handle = None
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            result_text = 'SUCCEEDED'

        elif status == GoalStatus.STATUS_CANCELED:
            result_text = 'CANCELED'

        elif status == GoalStatus.STATUS_ABORTED:
            result_text = 'ABORTED'

        else:
            result_text = f'UNKNOWN_STATUS_{status}'

        self.publish_status(result_text)

        self.get_logger().info(
            f'Navigation finished: {result_text}'
        )

        self.busy = False
        self.goal_handle = None

    def cancel_callback(self, request, response):

        if self.goal_handle is None or not self.busy:
            response.success = False
            response.message = 'No active accepted goal.'
            return response

        try:
            future = self.goal_handle.cancel_goal_async()
            future.add_done_callback(
                self.cancel_response_callback
            )

            response.success = True
            response.message = 'Cancellation request sent.'

            self.publish_status('CANCEL_REQUESTED')

        except Exception as error:
            response.success = False
            response.message = str(error)

        return response

    def cancel_response_callback(self, future):

        try:
            response = future.result()

            if len(response.goals_canceling) > 0:
                self.get_logger().info(
                    'Nav2 accepted the cancellation request.'
                )
            else:
                self.get_logger().warn(
                    'Nav2 did not confirm goal cancellation.'
                )

        except Exception as error:
            self.get_logger().error(
                f'Cancellation response error: {error}'
            )


def main(args=None):

    rclpy.init(args=args)
    node = Nav2GoalClient()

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