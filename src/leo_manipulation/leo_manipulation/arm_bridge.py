
#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, Int32

from pymycobot.mycobot280 import MyCobot280


class ArmBridge(Node):

    def __init__(self):
        super().__init__("arm_bridge")

        # Connect to the physical myCobot 280 Pi
        self.mc = MyCobot280("/dev/ttyAMA0", 1000000)

        self.joint_names = [
            "joint1",
            "joint2",
            "joint3",
            "joint4",
            "joint5",
            "joint6",
        ]

        # Conservative software limits in degrees.
        # These do not replace physical collision checks.
        self.joint_limits = [
            (-150.0, 150.0),
            (-120.0, 120.0),
            (-120.0, 120.0),
            (-120.0, 120.0),
            (-120.0, 120.0),
            (-160.0, 160.0),
        ]

        self.arm_speed = 10
        self.gripper_speed = 15

        self.last_angles = None
        self.last_feedback = 0.0

        self.last_arm_command = -100.0
        self.last_gripper_command = -100.0

        self.arm_cooldown = 4.0
        self.gripper_cooldown = 4.0

        # Joint state feedback
        self.joint_pub = self.create_publisher(
            JointState,
            "/joint_states",
            10,
        )

        # Joint jog control:
        # [joint_id, delta_degrees]
        self.create_subscription(
            Float64MultiArray,
            "/arm/jog_deg",
            self.on_jog,
            10,
        )

        # Software stop
        self.create_subscription(
            Bool,
            "/arm/stop",
            self.on_stop,
            10,
        )

        # Gripper command:
        # 0 = OPEN, 1 = CLOSE
        self.create_subscription(
            Int32,
            "/arm/gripper_command",
            self.on_gripper_command,
            10,
        )

        # Gripper position feedback
        self.gripper_pub = self.create_publisher(
            Int32,
            "/arm/gripper_value",
            10,
        )

        # Read physical joint angles every 0.5 seconds
        self.create_timer(
            0.5,
            self.publish_state,
        )

        # Read gripper value every 1 second
        self.create_timer(
            1.0,
            self.publish_gripper_state,
        )

        self.get_logger().info(
            "Arm bridge ready: 6 joints + gripper"
        )

    # -------------------------------------------------
    # Read real joint angles and publish /joint_states
    # -------------------------------------------------

    def publish_state(self):
        try:
            angles = self.mc.get_angles()

            if not isinstance(angles, (list, tuple)):
                return

            if len(angles) != 6:
                return

            if not all(
                isinstance(a, (int, float))
                and math.isfinite(a)
                for a in angles
            ):
                return

            self.last_angles = list(angles)
            self.last_feedback = time.monotonic()

            msg = JointState()
            msg.header.stamp = (
                self.get_clock().now().to_msg()
            )

            msg.name = self.joint_names
            msg.position = [
                math.radians(a)
                for a in angles
            ]

            self.joint_pub.publish(msg)

        except Exception as e:
            self.get_logger().warning(
                f"Joint feedback failed: {e}"
            )

    # -------------------------------------------------
    # Control an individual joint
    # -------------------------------------------------

    def on_jog(self, msg):
        if len(msg.data) != 2:
            self.get_logger().warning(
                "Invalid jog command"
            )
            return

        joint_id_raw, delta = msg.data

        if not (
            math.isfinite(joint_id_raw)
            and math.isfinite(delta)
        ):
            return

        if joint_id_raw != int(joint_id_raw):
            return

        joint_id = int(joint_id_raw)

        if not 1 <= joint_id <= 6:
            return

        if abs(delta) not in (2.0, 5.0):
            self.get_logger().warning(
                "Only 2 or 5 degree jogs are allowed"
            )
            return

        now = time.monotonic()

        if (
            self.last_angles is None
            or now - self.last_feedback > 2.0
        ):
            self.get_logger().warning(
                "Rejected: joint feedback unavailable"
            )
            return

        if (
            now - self.last_arm_command
            < self.arm_cooldown
        ):
            self.get_logger().warning(
                "Rejected: arm cooldown"
            )
            return

        try:
            if self.mc.is_power_on() != 1:
                self.get_logger().warning(
                    "Rejected: servos not powered"
                )
                return

            current = self.last_angles[joint_id - 1]
            target = current + delta

            lower, upper = self.joint_limits[
                joint_id - 1
            ]

            if not lower <= target <= upper:
                self.get_logger().warning(
                    f"Joint {joint_id}: "
                    f"target {target:.2f} outside "
                    f"software limits"
                )
                return

            self.last_arm_command = now

            self.get_logger().info(
                f"Joint {joint_id}: "
                f"{current:.2f} -> {target:.2f}"
            )

            self.mc.send_angle(
                joint_id,
                target,
                self.arm_speed,
            )

        except Exception as e:
            self.get_logger().error(
                f"Joint command failed: {e}"
            )

    # -------------------------------------------------
    # Read physical gripper value
    # -------------------------------------------------

    def publish_gripper_state(self):
        try:
            value = self.mc.get_gripper_value()

            if not isinstance(value, (int, float)):
                return

            if not math.isfinite(value):
                return

            if not 0 <= value <= 100:
                return

            msg = Int32()
            msg.data = int(value)

            self.gripper_pub.publish(msg)

        except Exception as e:
            self.get_logger().warning(
                f"Gripper feedback failed: {e}"
            )

    # -------------------------------------------------
    # Control physical gripper
    #
    # 0 = OPEN
    # 1 = CLOSE
    # -------------------------------------------------

    def on_gripper_command(self, msg):
        if msg.data not in (0, 1):
            self.get_logger().warning(
                "Invalid gripper command"
            )
            return

        now = time.monotonic()

        if now - self.last_feedback > 2.0:
            self.get_logger().warning(
                "Rejected: arm feedback unavailable"
            )
            return

        if (
            now - self.last_gripper_command
            < self.gripper_cooldown
        ):
            self.get_logger().warning(
                "Rejected: gripper cooldown"
            )
            return

        try:
            if self.mc.is_power_on() != 1:
                self.get_logger().warning(
                    "Rejected: servos not powered"
                )
                return

            self.last_gripper_command = now

            if msg.data == 0:
                self.get_logger().info(
                    "Opening gripper"
                )
            else:
                self.get_logger().info(
                    "Closing gripper"
                )

            self.mc.set_gripper_state(
                msg.data,
                self.gripper_speed,
            )

        except Exception as e:
            self.get_logger().error(
                f"Gripper command failed: {e}"
            )

    # -------------------------------------------------
    # Software stop (not a hardware emergency stop)
    # -------------------------------------------------

    def on_stop(self, msg):
        if not msg.data:
            return

        self.get_logger().warning(
            "Software STOP requested"
        )

        try:
            self.mc.stop()
        except Exception as e:
            self.get_logger().error(
                f"Arm stop failed: {e}"
            )

        try:
            self.mc.gripper_stop()
        except Exception as e:
            self.get_logger().warning(
                f"Gripper stop unavailable: {e}"
            )


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = ArmBridge()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
