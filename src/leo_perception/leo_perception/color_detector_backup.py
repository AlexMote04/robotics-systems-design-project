import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import cv2
import numpy as np

import time


class ColorDetector(Node):

    def __init__(self):

        super().__init__("color_detector")

        # STEP 1: Create CvBridge
        self.bridge = CvBridge()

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

        # STEP 4: Define HSV colour ranges
        self.color_ranges = {
            "red": [([0, 100, 70], [10, 255, 255]), ([170, 100, 70], [179, 255, 255])],
            "blue": [([100, 100, 50], [130, 255, 255])],
            "green": [([35, 70, 50], [85, 255, 255])],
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
