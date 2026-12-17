
#!/usr/bin/env python3

import math
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, Int32


class ArmGUI:

    def __init__(self):
        # -----------------------------------------
        # ROS 2
        # -----------------------------------------
        rclpy.init()
        self.node = Node("arm_control_gui")

        self.jog_pub = self.node.create_publisher(
            Float64MultiArray, "/arm/jog_deg", 10
        )

        self.stop_pub = self.node.create_publisher(
            Bool, "/arm/stop", 10
        )

        self.gripper_pub = self.node.create_publisher(
            Int32, "/arm/gripper_command", 10
        )

        self.node.create_subscription(
            JointState,
            "/joint_states",
            self.on_joint_state,
            10
        )

        self.node.create_subscription(
            Int32,
            "/arm/gripper_value",
            self.on_gripper_state,
            10
        )

        # -----------------------------------------
        # State
        # -----------------------------------------
        self.joint_names = [
            "joint1", "joint2", "joint3",
            "joint4", "joint5", "joint6"
        ]

        self.joint_angles = [None] * 6

        self.last_joint_feedback = 0.0
        self.last_gripper_feedback = 0.0

        self.last_arm_command = -100.0
        self.last_gripper_command = -100.0

        self.command_cooldown = 4.0
        self.feedback_timeout = 3.0

        self.gripper_value = None
        self.running = True

        # -----------------------------------------
        # Tkinter window
        # -----------------------------------------
        self.root = tk.Tk()
        self.root.title("myCobot 280 Pi - ROS 2 Controller")
        self.root.geometry("560x630")
        self.root.minsize(520, 600)

        self.root.protocol(
            "WM_DELETE_WINDOW",
            self.close
        )

        self.step_var = tk.IntVar(value=2)
        self.angle_vars = [
            tk.StringVar(value="--")
            for _ in range(6)
        ]

        self.gripper_var = tk.StringVar(value="--")
        self.connection_var = tk.StringVar(
            value="Waiting for robot feedback..."
        )
        self.status_var = tk.StringVar(
            value="Ready"
        )

        self.build_gui()

        # Start ROS processing in Tkinter's event loop
        self.root.after(100, self.tick)

    # ---------------------------------------------
    # Build GUI
    # ---------------------------------------------
    def build_gui(self):

        container = ttk.Frame(
            self.root,
            padding=15
        )
        container.pack(
            fill="both",
            expand=True
        )

        ttk.Label(
            container,
            text="myCobot 280 Pi Controller",
            font=("Arial", 17, "bold")
        ).pack(pady=(0, 8))

        ttk.Label(
            container,
            textvariable=self.connection_var
        ).pack(pady=(0, 10))

        # -----------------------------------------
        # Joint control
        # -----------------------------------------
        joint_frame = ttk.LabelFrame(
            container,
            text="6-Axis Joint Control",
            padding=12
        )
        joint_frame.pack(
            fill="x",
            pady=5
        )

        step_frame = ttk.Frame(joint_frame)
        step_frame.pack(pady=(0, 10))

        ttk.Label(
            step_frame,
            text="Jog step:"
        ).pack(side="left", padx=5)

        ttk.Radiobutton(
            step_frame,
            text="2°",
            variable=self.step_var,
            value=2
        ).pack(side="left", padx=8)

        ttk.Radiobutton(
            step_frame,
            text="5°",
            variable=self.step_var,
            value=5
        ).pack(side="left", padx=8)

        self.jog_buttons = []

        for i in range(6):

            row = ttk.Frame(joint_frame)
            row.pack(
                fill="x",
                pady=5
            )

            ttk.Label(
                row,
                text=f"Joint {i + 1}",
                width=12
            ).pack(side="left")

            ttk.Label(
                row,
                textvariable=self.angle_vars[i],
                width=12
            ).pack(side="left", padx=8)

            minus_button = ttk.Button(
                row,
                text="−",
                width=8,
                command=lambda j=i + 1:
                    self.jog(j, -1)
            )
            minus_button.pack(
                side="left",
                padx=5
            )

            plus_button = ttk.Button(
                row,
                text="+",
                width=8,
                command=lambda j=i + 1:
                    self.jog(j, 1)
            )
            plus_button.pack(
                side="left",
                padx=5
            )

            self.jog_buttons.extend([
                minus_button,
                plus_button
            ])

        # -----------------------------------------
        # Gripper control
        # -----------------------------------------
        gripper_frame = ttk.LabelFrame(
            container,
            text="Adaptive Gripper",
            padding=12
        )
        gripper_frame.pack(
            fill="x",
            pady=10
        )

        value_row = ttk.Frame(gripper_frame)
        value_row.pack(pady=5)

        ttk.Label(
            value_row,
            text="Gripper value:"
        ).pack(side="left", padx=5)

        ttk.Label(
            value_row,
            textvariable=self.gripper_var,
            font=("Arial", 11, "bold")
        ).pack(side="left", padx=5)

        gripper_buttons = ttk.Frame(gripper_frame)
        gripper_buttons.pack(pady=8)

        self.open_button = ttk.Button(
            gripper_buttons,
            text="OPEN GRIPPER",
            command=lambda:
                self.control_gripper(0)
        )
        self.open_button.pack(
            side="left",
            padx=8
        )

        self.close_button = ttk.Button(
            gripper_buttons,
            text="CLOSE GRIPPER",
            command=lambda:
                self.control_gripper(1)
        )
        self.close_button.pack(
            side="left",
            padx=8
        )

        # -----------------------------------------
        # Software stop
        # -----------------------------------------
        self.stop_button = tk.Button(
            container,
            text="SOFTWARE STOP",
            command=self.stop,
            bg="#b71c1c",
            fg="white",
            font=("Arial", 12, "bold"),
            height=2
        )
        self.stop_button.pack(
            fill="x",
            pady=(10, 5)
        )

        ttk.Label(
            container,
            text="Software STOP is not a hardware emergency stop.",
            foreground="#b71c1c"
        ).pack(pady=3)

        ttk.Label(
            container,
            textvariable=self.status_var,
            wraplength=500
        ).pack(pady=5)

        # Disable controls until real feedback arrives
        self.update_buttons()

    # ---------------------------------------------
    # Receive joint feedback
    # ---------------------------------------------
    def on_joint_state(self, msg):

        positions = dict(
            zip(msg.name, msg.position)
        )

        if not all(
            name in positions
            for name in self.joint_names
        ):
            return

        angles = []

        for name in self.joint_names:
            value = positions[name]

            if not math.isfinite(value):
                return

            angles.append(math.degrees(value))

        self.joint_angles = angles
        self.last_joint_feedback = time.monotonic()

        for i, angle in enumerate(angles):
            self.angle_vars[i].set(
                f"{angle:.2f}°"
            )

    # ---------------------------------------------
    # Receive gripper feedback
    # ---------------------------------------------
    def on_gripper_state(self, msg):

        if not 0 <= msg.data <= 100:
            return

        self.gripper_value = msg.data
        self.last_gripper_feedback = time.monotonic()

        self.gripper_var.set(
            str(msg.data)
        )

    # ---------------------------------------------
    # Joint jog command
    # ---------------------------------------------
    def jog(self, joint_id, direction):

        now = time.monotonic()

        if not self.arm_ready():
            self.status_var.set(
                "Arm unavailable: check robot feedback."
            )
            return

        if (
            now - self.last_arm_command
            < self.command_cooldown
        ):
            return

        step = self.step_var.get()

        if step not in (2, 5):
            return

        delta = direction * step

        msg = Float64MultiArray()
        msg.data = [
            float(joint_id),
            float(delta)
        ]

        self.jog_pub.publish(msg)

        self.last_arm_command = now

        self.status_var.set(
            f"Joint {joint_id}: requested {delta:+d}°"
        )

    # ---------------------------------------------
    # Gripper command
    # 0 = open, 1 = close
    # ---------------------------------------------
    def control_gripper(self, state):

        now = time.monotonic()

        if state not in (0, 1):
            return

        if not self.gripper_ready():
            self.status_var.set(
                "Gripper controller unavailable."
            )
            return

        if (
            now - self.last_gripper_command
            < self.command_cooldown
        ):
            return

        msg = Int32()
        msg.data = state

        self.gripper_pub.publish(msg)
        self.last_gripper_command = now

        action = (
            "OPEN" if state == 0
            else "CLOSE"
        )

        self.status_var.set(
            f"Gripper {action} requested"
        )

    # ---------------------------------------------
    # Software stop
    # ---------------------------------------------
    def stop(self):

        msg = Bool()
        msg.data = True

        self.stop_pub.publish(msg)

        self.status_var.set(
            "Software STOP requested"
        )

    # ---------------------------------------------
    # Connection checks
    # ---------------------------------------------
    def feedback_ready(self):

        return (
            time.monotonic()
            - self.last_joint_feedback
            <= self.feedback_timeout
        )

    def arm_ready(self):

        return (
            self.feedback_ready()
            and self.node.count_subscribers(
                "/arm/jog_deg"
            ) > 0
        )

    def gripper_ready(self):

        # Gripper readback is shown when supported.
        # It is not required to send OPEN/CLOSE.
        return (
            self.feedback_ready()
            and self.node.count_subscribers(
                "/arm/gripper_command"
            ) > 0
        )

    # ---------------------------------------------
    # Enable/disable buttons
    # ---------------------------------------------
    def update_buttons(self):

        arm_enabled = self.arm_ready()
        gripper_enabled = self.gripper_ready()

        now = time.monotonic()

        if (
            now - self.last_arm_command
            < self.command_cooldown
        ):
            arm_enabled = False

        if (
            now - self.last_gripper_command
            < self.command_cooldown
        ):
            gripper_enabled = False

        for button in self.jog_buttons:
            button.configure(
                state=(
                    "normal" if arm_enabled
                    else "disabled"
                )
            )

        for button in (
            self.open_button,
            self.close_button
        ):
            button.configure(
                state=(
                    "normal" if gripper_enabled
                    else "disabled"
                )
            )

        if self.feedback_ready():
            self.connection_var.set(
                "Robot feedback: CONNECTED"
            )
        else:
            self.connection_var.set(
                "Robot feedback: DISCONNECTED"
            )

        if (
            self.last_gripper_feedback > 0
            and now - self.last_gripper_feedback > 3.0
        ):
            self.gripper_var.set(
                "-- (stale)"
            )

    # ---------------------------------------------
    # ROS + Tkinter event loop
    # ---------------------------------------------
    def tick(self):

        if not self.running:
            return

        try:
            rclpy.spin_once(
                self.node,
                timeout_sec=0.0
            )

            self.update_buttons()

        except Exception as e:
            self.status_var.set(
                f"ROS error: {e}"
            )

        if self.running:
            self.root.after(
                100,
                self.tick
            )

    # ---------------------------------------------
    # Shutdown
    # ---------------------------------------------
    def close(self):

        self.running = False

        self.node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main(args=None):
    gui = ArmGUI()
    gui.run()


if __name__ == "__main__":
    main()
