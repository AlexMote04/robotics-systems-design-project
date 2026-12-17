from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge

import cv2
import numpy as np

import time


class ColorDetector(Node):

    def __init__(self):

        super().__init__("color_detector")

        # STEP 1: Create CvBridge
        self.bridge = CvBridge()

        # Depth data in a RealSense ROS 16UC1 image is normally in millimetres.
        # Verify this against an object at a known distance before using it to navigate.
        self.declare_parameter("depth_scale", 0.001)  # metres per integer unit
        self.depth_scale = float(self.get_parameter("depth_scale").value)

        # Match by message timestamps without blocking the live RGB callback.
        # The RealSense streams previously reported matching timestamps.
        self.declare_parameter("max_depth_time_diff_ms", 10.0)
        self.max_depth_time_diff_ms = float(
            self.get_parameter("max_depth_time_diff_ms").value
        )
        if self.depth_scale <= 0 or self.max_depth_time_diff_ms < 0:
            raise ValueError("depth_scale must be > 0 and time tolerance >= 0")

        # Disabled by default to minimise outgoing image traffic. Enable to
        # display distances in RViz without affecting the ordinary RGB topic.
        self.declare_parameter("publish_depth_overlay", True)
        self.publish_depth_overlay = bool(
            self.get_parameter("publish_depth_overlay").value
        )

        # A few recent frames of each kind; both callbacks remain independent.
        self.pending_rgb = deque(maxlen=6)
        self.pending_depth = deque(maxlen=6)
        self.matched_pairs = 0
        self.last_depth_results = []

        # CameraInfo supplies the *current* colour camera calibration.
        # Since the depth image is aligned to colour, its pixels share
        # the colour image's (u, v) coordinates.
        self.intrinsics = None
        self.camera_info_subscription = self.create_subscription(
            CameraInfo,
            "/camera/camera/color/camera_info",
            self.camera_info_callback,
            qos_profile_sensor_data,
        )

        # STEP 2: Subscribe to the RealSense RGB camera
        self.subscription = self.create_subscription(
            Image,
            "/camera/camera/color/image_raw",
            self.image_callback,
            qos_profile_sensor_data,
        )

        # Subscribe to the aligned depth image
        self.depth_subscription = self.create_subscription(
            Image,
            "/camera/camera/aligned_depth_to_color/image_raw",
            self.depth_callback,
            qos_profile_sensor_data,
        )

        # STEP 3: Publisher for the original annotated image
        self.publisher = self.create_publisher(Image, "/perception/annotated_image", 10)

        # Optional *separate* display of matched RGB detections + depth values.
        self.depth_publisher = self.create_publisher(
            Image, "/perception/depth_annotated_image", 10
        )

        # STEP 4: Define HSV colour ranges
        self.color_ranges = {
            "red": [([0, 100, 70], [10, 255, 255]), ([170, 100, 70], [179, 255, 255])],
            "blue": [([100, 100, 40], [130, 255, 255])],
            "green": [([35, 70, 50], [95, 255, 255])],
            "yellow": [([20, 100, 100], [35, 255, 255])],
        }

        # Colours used to draw detections on the RGB image
        self.draw_colors = {
            "red": (0, 0, 255),
            "blue": (255, 0, 0),
            "green": (0, 255, 0),
            "yellow": (0, 255, 255),
        }

        # STEP 5: Create a publisher for each colour mask
        self.mask_publishers = {}

        for color in self.color_ranges:

            topic_name = f"/perception/mask/{color}"

            self.mask_publishers[color] = self.create_publisher(Image, topic_name, 10)

        self.first_frame_received = False

        self.first_depth_frame_received = False

        # Performance monitoring
        self.frames_processed = 0
        self.total_processing_time = 0.0
        self.monitor_start_time = time.perf_counter()

        self.get_logger().info("Multi-colour HSV detector started")

    def image_callback(self, msg):

        # Start timing this image
        start_time = time.perf_counter()

        # STEP 6: Convert ROS image to OpenCV
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

        # STEP 7: Convert BGR image to HSV
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Store each detected contour to evaluate when its depth frame arrives.
        detections = []

        # STEP 8: Process each colour
        for color, ranges in self.color_ranges.items():

            # Create an initially black mask
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)

            # Process every HSV range for this colour
            for lower, upper in ranges:

                lower_hsv = np.array(lower, dtype=np.uint8)

                upper_hsv = np.array(upper, dtype=np.uint8)

                current_mask = cv2.inRange(hsv, lower_hsv, upper_hsv)

                # Combine the masks
                mask = cv2.bitwise_or(mask, current_mask)

                # Additional filtering for dark blue objects
                if color == "blue":

                    # Separate the BGR colour channels
                    b, g, r = cv2.split(frame.astype(np.int16))

                    # Require blue to dominate red and green
                    blue_dominant = (b - g >= 16) & (b - r >= 35)

                    # Convert Boolean mask into a binary image
                    blue_dominant = blue_dominant.astype(np.uint8) * 255

                    # Combine HSV mask with blue dominance mask
                    mask = cv2.bitwise_and(mask, blue_dominant)

            # STEP 8A: Create a morphological kernel
            kernel = np.ones((3, 3), dtype=np.uint8)

            # STEP 8B: Apply morphological opening
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

            # STEP 8C: Apply morphological closing
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            # STEP 8D: Detect contours in the cleaned mask
            contours, _ = cv2.findContours(
                mask.copy(),
                cv2.RETR_EXTERNAL,
                cv2.CHAIN_APPROX_SIMPLE,
            )

            # STEP 8E: Process each detected contour
            for contour in contours:

                # Calculate contour area
                area = cv2.contourArea(contour)

                # Ignore very small regions
                if area < 300:
                    continue

                # STEP 8F: Calculate the bounding box
                x, y, w, h = cv2.boundingRect(contour)

                # STEP 8G: Calculate image moments
                moments = cv2.moments(contour)

                # Avoid division by zero
                if moments["m00"] == 0:
                    continue

                # Calculate contour centroid
                u = int(moments["m10"] / moments["m00"])
                v = int(moments["m01"] / moments["m00"])

                # Keep the contour for depth estimation once the matching
                # aligned depth image arrives (not necessarily before RGB).
                detections.append(
                    {
                        "color": color,
                        "u": u,
                        "v": v,
                        "x": x,
                        "y": y,
                        "w": w,
                        "h": h,
                        "contour": contour,
                    }
                )

                # STEP 8H: Draw the contour boundary
                cv2.drawContours(
                    frame,
                    [contour],
                    -1,
                    self.draw_colors[color],
                    2,
                )

                # STEP 8I: Draw bounding box
                cv2.rectangle(
                    frame,
                    (x, y),
                    (x + w, y + h),
                    self.draw_colors[color],
                    2,
                )

                # STEP 8J: Draw centroid
                cv2.circle(
                    frame,
                    (u, v),
                    4,
                    (255, 255, 255),
                    -1,
                )

                # STEP 8K: Display colour and coordinates
                cv2.putText(
                    frame,
                    f"{color.upper()} ({u}, {v})",
                    (x, max(20, y - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (255, 255, 255),
                    2,
                )

            # STEP 9: Convert binary mask to ROS Image
            mask_msg = self.bridge.cv2_to_imgmsg(mask, encoding="mono8")

            mask_msg.header = msg.header

            # STEP 10: Publish the colour mask
            self.mask_publishers[color].publish(mask_msg)

        # STEP 11: Annotate original image
        cv2.putText(
            frame,
            "LEO MULTI-COLOUR DETECTOR",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2,
        )

        # STEP 12: Publish annotated image
        output = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")

        output.header = msg.header

        self.publisher.publish(output)

        # Record the already-processed detections for a matching depth frame.
        # The normal annotated image is published immediately, even if depth
        # has not arrived yet. Do not cache full RGB images unless needed.
        self.pending_rgb.append(
            {
                "stamp_ns": self._stamp_ns(msg),
                "detections": detections,
                "header": msg.header,
                "frame": frame.copy() if self.publish_depth_overlay else None,
                "size": frame.shape[:2],
            }
        )
        self._process_matched_pairs()

        if not self.first_frame_received:

            height, width = frame.shape[:2]

            self.get_logger().info(f"RGB image received: {width}x{height}")

            self.first_frame_received = True

        # Calculate processing time for this image
        processing_time = time.perf_counter() - start_time

        # Update performance statistics
        self.frames_processed += 1
        self.total_processing_time += processing_time

        # Display statistics every 50 frames
        if self.frames_processed % 50 == 0:

            if self.frames_processed >= 100 and self.matched_pairs == 0:
                self.get_logger().warn(
                    "No RGB/depth timestamp matches yet; check aligned depth "
                    "topic and max_depth_time_diff_ms"
                )

            elapsed_time = time.perf_counter() - self.monitor_start_time

            average_processing_time = self.total_processing_time / self.frames_processed

            callback_fps = self.frames_processed / elapsed_time

            self.get_logger().info(
                f"Callback rate: {callback_fps:.2f} FPS | "
                f"Average processing: "
                f"{average_processing_time * 1000:.2f} ms"
            )

    def camera_info_callback(self, msg):
        """Update intrinsics when RealSense publishes camera calibration."""
        fx, fy = float(msg.k[0]), float(msg.k[4])
        cx, cy = float(msg.k[2]), float(msg.k[5])

        if fx <= 0 or fy <= 0 or msg.width <= 0 or msg.height <= 0:
            self.get_logger().warn(
                "Invalid colour camera calibration; cannot calculate 3D points",
                throttle_duration_sec=10.0,
            )
            self.intrinsics = None
            return

        new_intrinsics = {
            "fx": fx,
            "fy": fy,
            "cx": cx,
            "cy": cy,
            "width": msg.width,
            "height": msg.height,
            "frame_id": msg.header.frame_id,
        }
        if self.intrinsics is None or any(
            self.intrinsics[key] != new_intrinsics[key] for key in new_intrinsics
        ):
            self.get_logger().info(
                f"Colour camera calibration: fx={fx:.2f}, fy={fy:.2f}, "
                f"cx={cx:.2f}, cy={cy:.2f} | "
                f"{msg.width}x{msg.height} | frame={msg.header.frame_id}"
            )
        self.intrinsics = new_intrinsics

    def pixel_to_camera_xyz(self, u, v, z_m, image_size, frame_id):
        """Return (X,Y,Z) metres in the camera optical frame, or None.

        (u,v) is an RGB-image pixel and z_m is *optical-axis* depth.
        We use the colour camera K matrix because aligned depth and RGB
        are indexed in the same image grid.
        """
        info = self.intrinsics
        if info is None or z_m is None:
            return None

        height, width = image_size
        if (
            width != info["width"]
            or height != info["height"]
            or frame_id != info["frame_id"]
        ):
            self.get_logger().warn(
                "CameraInfo dimensions/frame do not match RGB image; "
                "3D estimate skipped",
                throttle_duration_sec=10.0,
            )
            return None

        x_m = (u - info["cx"]) * z_m / info["fx"]
        y_m = (v - info["cy"]) * z_m / info["fy"]
        return (x_m, y_m, z_m)

    @staticmethod
    def _stamp_ns(msg):
        """Convert a ROS image timestamp to integer nanoseconds."""
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def depth_callback(self, msg):
        """Cache depth frames and match them to already-processed RGB frames."""
        if msg.encoding not in ("16UC1", "32FC1"):
            self.get_logger().warn(
                f"Unsupported depth encoding: {msg.encoding} (expected 16UC1/32FC1)",
                throttle_duration_sec=10.0,
            )
            return

        depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")

        if not self.first_depth_frame_received:
            height, width = depth_image.shape[:2]
            self.get_logger().info(f"Depth image received: {width}x{height}")
            self.get_logger().info(f"Depth encoding: {msg.encoding}")
            self.get_logger().info(f"NumPy data type: {depth_image.dtype}")
            self.get_logger().info(f"Depth frame: {msg.header.frame_id}")
            self.first_depth_frame_received = True

        self.pending_depth.append(
            {
                "stamp_ns": self._stamp_ns(msg),
                "image": depth_image,
                "encoding": msg.encoding,
            }
        )
        self._process_matched_pairs()

    def _process_matched_pairs(self):
        """Find near-equal timestamps using short buffers, without message_filters.

        Either callback can arrive first. Unmatched frames are dropped when a
        buffer fills; importantly, the RGB display is never held up waiting.
        """
        while self.pending_rgb and self.pending_depth:
            difference, rgb_idx, depth_idx = min(
                (
                    abs(rgb["stamp_ns"] - depth["stamp_ns"]),
                    rgb_idx,
                    depth_idx,
                )
                for rgb_idx, rgb in enumerate(self.pending_rgb)
                for depth_idx, depth in enumerate(self.pending_depth)
            )
            difference_ms = difference / 1_000_000.0
            if difference_ms > self.max_depth_time_diff_ms:
                break

            rgb_record = self.pending_rgb[rgb_idx]
            depth_record = self.pending_depth[depth_idx]
            del self.pending_rgb[rgb_idx]
            del self.pending_depth[depth_idx]

            if rgb_record["size"] != depth_record["image"].shape[:2]:
                self.get_logger().warn(
                    "RGB and aligned depth image dimensions differ; skipping pair",
                    throttle_duration_sec=10.0,
                )
                continue

            self._process_depth_for_detections(rgb_record, depth_record, difference_ms)

    def _process_depth_for_detections(self, rgb_record, depth_record, difference_ms):
        depth_image = depth_record["image"]
        # 32FC1 generally stores metres. The RealSense 16UC1 topic stores
        # integer depth; by default we interpret units as millimetres.
        scale = self.depth_scale if depth_record["encoding"] == "16UC1" else 1.0
        annotated = rgb_record["frame"]
        summary = []
        results = []

        for detection in rgb_record["detections"]:
            x, y = detection["x"], detection["y"]
            w, h = detection["w"], detection["h"]
            contour = detection["contour"]

            # Only inspect pixels within this one contour, not its entire box.
            mask_roi = np.zeros((h, w), dtype=np.uint8)
            local_contour = contour - np.array([[[x, y]]], dtype=contour.dtype)
            cv2.drawContours(mask_roi, [local_contour], -1, 255, thickness=-1)

            # Keep off contour boundaries where background depth can leak in.
            if w >= 5 and h >= 5:
                mask_roi = cv2.erode(
                    mask_roi, np.ones((3, 3), dtype=np.uint8), iterations=1
                )

            roi_depth = depth_image[y : y + h, x : x + w]
            values = roi_depth[mask_roi != 0]
            # Reject missing measurements and unreasonable depth values.
            valid = values[
                np.isfinite(values) & (values * scale >= 0.15) & (values * scale <= 5.0)
            ]

            z_m = float(np.median(valid) * scale) if valid.size >= 20 else None
            name = detection["color"].upper()
            u, v = detection["u"], detection["v"]
            xyz = self.pixel_to_camera_xyz(
                u, v, z_m, rgb_record["size"], rgb_record["header"].frame_id
            )
            x_m, y_m = (xyz[0], xyz[1]) if xyz is not None else (None, None)
            value_text = f"{z_m:.2f} m" if z_m is not None else "N/A"
            if xyz is not None:
                summary.append(
                    f"{name} ({u},{v}) XYZ=({x_m:.2f}, {y_m:.2f}, " f"{z_m:.2f}) m"
                )
            else:
                summary.append(f"{name} ({u},{v}) Z={value_text}, XYZ=N/A")

            # These are candidate detections, not yet classified as
            # PRODUCT or BIN. Classification comes in Stage 5.6.
            results.append(
                {
                    "color": detection["color"],
                    "u": u,
                    "v": v,
                    "x_m": x_m,
                    "y_m": y_m,
                    "z_m": z_m,
                    "frame_id": rgb_record["header"].frame_id,
                }
            )

            if annotated is not None:
                # One line per candidate keeps the image easier to read.
                label = (
                    f"XYZ: ({x_m:+.2f}, {y_m:+.2f}, {z_m:.2f}) m"
                    if xyz is not None
                    else f"Z: {value_text} | XYZ: N/A"
                )
                label_y = y + h + 18
                if label_y > annotated.shape[0] - 10:
                    label_y = max(14, y - 25)
                # Keep long labels inside the image where possible.
                label_x = min(x, max(0, annotated.shape[1] - 280))
                cv2.putText(
                    annotated,
                    label,
                    (label_x, label_y),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.44,
                    (255, 255, 255),
                    1,
                )

        self.last_depth_results = results
        self.matched_pairs += 1
        if annotated is not None:
            output = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
            output.header = rgb_record["header"]
            self.depth_publisher.publish(output)

        if self.matched_pairs % 20 == 0:
            details = "; ".join(summary) if summary else "no colour contours"
            self.get_logger().info(
                f"Depth pair {self.matched_pairs} | "
                f"timestamp difference {difference_ms:.2f} ms | {details}"
            )


def main(args=None):

    rclpy.init(args=args)

    node = ColorDetector()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
