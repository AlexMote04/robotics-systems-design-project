import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from message_filters import Subscriber, TimeSynchronizer, ApproximateTimeSynchronizer

import cv2
import numpy as np

import time


class ColorDetector(Node):

    def __init__(self):

        super().__init__("color_detector")

        # STEP 1: Create CvBridge and initialise synchronisation counter
        self.bridge = CvBridge()
        self.sync_count = 0

        # Select synchronisation mode at runtime for a fair A/B test.
        #   off:    Original independent RGB/depth callbacks (baseline).
        #   exact:  Only pair messages with identical header timestamps.
        #   approx: Match timestamps within 20 ms, with a short queue.
        self.declare_parameter("sync_mode", "exact")
        self.sync_mode = self.get_parameter("sync_mode").value

        if self.sync_mode == "off":
            self.subscription = self.create_subscription(
                Image,
                "/camera/camera/color/image_raw",
                self.image_callback,
                qos_profile_sensor_data,
            )
            self.depth_subscription = self.create_subscription(
                Image,
                "/camera/camera/aligned_depth_to_color/image_raw",
                self.depth_callback,
                qos_profile_sensor_data,
            )

        elif self.sync_mode in ("exact", "approx"):
            self.rgb_sub = Subscriber(
                self,
                Image,
                "/camera/camera/color/image_raw",
                qos_profile=qos_profile_sensor_data,
            )
            self.depth_sub = Subscriber(
                self,
                Image,
                "/camera/camera/aligned_depth_to_color/image_raw",
                qos_profile=qos_profile_sensor_data,
            )
            if self.sync_mode == "exact":
                # The initial test logged 0.00 ms differences. This
                # avoids searching for approximate matches if timestamps
                # really are identical. If no pairs appear, try approx.
                self.synchronizer = TimeSynchronizer(
                    [self.rgb_sub, self.depth_sub], queue_size=3
                )
            else:
                self.synchronizer = ApproximateTimeSynchronizer(
                    [self.rgb_sub, self.depth_sub],
                    queue_size=3,
                    slop=0.02,
                )
            self.synchronizer.registerCallback(self.synced_callback)
        else:
            raise ValueError(
                "sync_mode must be one of: off, exact, approx"
            )

        # STEP 3: Publisher for the original annotated image
        self.publisher = self.create_publisher(Image, "/perception/annotated_image", 10)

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

        self.get_logger().info(
            f"Multi-colour HSV detector started | sync_mode={self.sync_mode}"
        )

    def synced_callback(self, rgb_msg, depth_msg):
        """Receive a timestamp-matched RGB/depth pair for processing."""
        self.sync_count += 1

        # Convert the message timestamps into nanoseconds for comparison.
        rgb_time_ns = (
            rgb_msg.header.stamp.sec * 1_000_000_000
            + rgb_msg.header.stamp.nanosec
        )
        depth_time_ns = (
            depth_msg.header.stamp.sec * 1_000_000_000
            + depth_msg.header.stamp.nanosec
        )
        difference_ms = abs(rgb_time_ns - depth_time_ns) / 1_000_000

        if self.sync_count == 1 or self.sync_count % 50 == 0:
            self.get_logger().info(
                f"Synchronised pair: {self.sync_count} | "
                f"Timestamp difference: {difference_ms:.2f} ms"
            )

        # Reuse the working RGB segmentation/contour pipeline unchanged.
        self.image_callback(rgb_msg)

        # For now this method only logs the first depth frame. In Stage 5.4
        # we will use depth_msg with each detected contour to measure depth.
        self.depth_callback(depth_msg)

    def image_callback(self, msg):

        # Start timing this image
        start_time = time.perf_counter()

        # STEP 6: Convert ROS image to OpenCV
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

        # STEP 7: Convert BGR image to HSV
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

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

            elapsed_time = time.perf_counter() - self.monitor_start_time

            average_processing_time = self.total_processing_time / self.frames_processed

            callback_fps = self.frames_processed / elapsed_time

            self.get_logger().info(
                f"Callback rate: {callback_fps:.2f} FPS | "
                f"Average processing: "
                f"{average_processing_time * 1000:.2f} ms"
            )

    def depth_callback(self, msg):

        # Only inspect the first depth frame
        if self.first_depth_frame_received:
            return

        # Convert ROS depth image to NumPy array
        depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")

        # Obtain depth image dimensions
        height, width = depth_image.shape[:2]

        # Display diagnostic information
        self.get_logger().info(f"Depth image received: {width}x{height}")

        self.get_logger().info(f"Depth encoding: {msg.encoding}")

        self.get_logger().info(f"NumPy data type: {depth_image.dtype}")

        self.get_logger().info(f"Depth frame: {msg.header.frame_id}")

        # Mark the first depth frame as received
        self.first_depth_frame_received = True


def main(args=None):

    rclpy.init(args=args)

    node = ColorDetector()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
