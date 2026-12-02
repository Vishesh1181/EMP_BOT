#!/usr/bin/env python3
"""Detect the demo's colored objects and report their base_link positions."""

import cv2
import message_filters
import numpy as np
import rclpy
import tf2_geometry_msgs  # Registers PointStamped conversions for tf2.
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


COLOR_RANGES = {
    "red": ((0, 10), (170, 179)),
    "green": ((36, 85),),
    "blue": ((86, 130),),
}
OBJECT_NAMES = {
    "red": "red box",
    "green": "green circle",
    "blue": "blue prism",
}
MIN_CONTOUR_AREA = 300
MIN_SATURATION = 80
MIN_VALUE = 50
STABLE_FRAMES = 3
DEPTH_PATCH_RADIUS = 2
PROCESS_INTERVAL_NS = 500_000_000  # Process at most 2 synchronized frames per second.
REPORT_INTERVAL_NS = 3_000_000_000  # Publish and log each object at most every 3 seconds.


def classify_silhouette(contour):
    """Describe the contour's 2D silhouette; this is not 3D shape recognition."""
    perimeter = cv2.arcLength(contour, True)
    if perimeter <= 0:
        return "unknown"
    polygon = cv2.approxPolyDP(contour, 0.04 * perimeter, True)
    if len(polygon) == 3:
        return "triangle"
    if len(polygon) == 4:
        _, _, width, height = cv2.boundingRect(polygon)
        ratio = width / float(height)
        return "square" if 0.90 <= ratio <= 1.10 else "rectangle"
    area = cv2.contourArea(contour)
    circularity = 4.0 * np.pi * area / (perimeter * perimeter)
    return "circle" if circularity >= 0.78 else "other"


class RgbdObjectDetector(Node):
    def __init__(self):
        super().__init__("rgbd_object_detector")
        self.declare_parameter("rgb_topic", "/rgbd_camera/image")
        self.declare_parameter("depth_topic", "/rgbd_camera/depth_image")
        self.declare_parameter("camera_info_topic", "/rgbd_camera/camera_info")
        self.declare_parameter("label_topic", "/camera/detected_color")
        self.declare_parameter("position_topic", "/camera/object_position")
        self.declare_parameter("base_frame", "base_link")

        self.bridge = CvBridge()
        self.camera_info = None
        self.visible_frame_counts = {}
        self.last_log_times = {}
        self.last_processed_stamp_ns = None
        self.last_tf_warning_ns = 0
        self.empty_frame_count = 0
        self.empty_view_reported = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.label_pub = self.create_publisher(
            String, self.get_parameter("label_topic").value, 10
        )
        self.position_pub = self.create_publisher(
            PointStamped, self.get_parameter("position_topic").value, 10
        )
        self.info_sub = self.create_subscription(
            CameraInfo,
            self.get_parameter("camera_info_topic").value,
            self.camera_info_callback,
            10,
        )
        self.rgb_sub = message_filters.Subscriber(
            self, Image, self.get_parameter("rgb_topic").value
        )
        self.depth_sub = message_filters.Subscriber(
            self, Image, self.get_parameter("depth_topic").value
        )
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], queue_size=10, slop=0.08
        )
        self.sync.registerCallback(self.image_depth_callback)
        self.get_logger().info(
            "Detecting red box, green circle, and blue prism; reporting coordinates "
            "in base_link"
        )

    def camera_info_callback(self, message):
        self.camera_info = message

    def find_colored_objects(self, frame):
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
        kernel = np.ones((5, 5), dtype=np.uint8)
        detections = []

        for color, hue_ranges in COLOR_RANGES.items():
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for hue_min, hue_max in hue_ranges:
                lower = np.array((hue_min, MIN_SATURATION, MIN_VALUE), dtype=np.uint8)
                upper = np.array((hue_max, 255, 255), dtype=np.uint8)
                mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower, upper))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            for contour in contours:
                area = cv2.contourArea(contour)
                if area < MIN_CONTOUR_AREA:
                    continue
                moments = cv2.moments(contour)
                if moments["m00"] == 0:
                    continue
                u = int(moments["m10"] / moments["m00"])
                v = int(moments["m01"] / moments["m00"])
                detections.append(
                    (color, OBJECT_NAMES[color], classify_silhouette(contour), u, v, area)
                )
        return detections

    def depth_at_pixel(self, depth_message, u, v):
        depth = self.bridge.imgmsg_to_cv2(
            depth_message, desired_encoding="passthrough"
        )
        if depth.ndim != 2:
            raise ValueError(f"Expected single-channel depth, got shape {depth.shape}")
        height, width = depth.shape
        if not (0 <= u < width and 0 <= v < height):
            return None

        radius = DEPTH_PATCH_RADIUS
        patch = depth[
            max(0, v - radius):min(height, v + radius + 1),
            max(0, u - radius):min(width, u + radius + 1),
        ].astype(np.float32)
        if depth_message.encoding == "16UC1":
            patch *= 0.001
        valid = patch[np.isfinite(patch) & (patch > 0.05) & (patch < 5.0)]
        return float(np.median(valid)) if valid.size else None

    def image_depth_callback(self, rgb_message, depth_message):
        if self.camera_info is None:
            return
        image_stamp_ns = (
            rgb_message.header.stamp.sec * 1_000_000_000
            + rgb_message.header.stamp.nanosec
        )
        if self.last_processed_stamp_ns is not None:
            elapsed_ns = image_stamp_ns - self.last_processed_stamp_ns
            if 0 <= elapsed_ns < PROCESS_INTERVAL_NS:
                return
            if elapsed_ns < 0:  # Simulation clock restarted.
                self.visible_frame_counts.clear()
                self.last_log_times.clear()
        self.last_processed_stamp_ns = image_stamp_ns

        fx, fy = self.camera_info.k[0], self.camera_info.k[4]
        cx, cy = self.camera_info.k[2], self.camera_info.k[5]
        if fx <= 0 or fy <= 0:
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(rgb_message, desired_encoding="bgr8")
            detections = self.find_colored_objects(frame)
        except (CvBridgeError, ValueError) as error:
            self.get_logger().error(f"Could not process RGB image: {error}")
            return

        visible_names = {item[1] for item in detections}
        all_names = set(self.visible_frame_counts) | visible_names
        for name in all_names:
            if name in visible_names:
                self.visible_frame_counts[name] = (
                    self.visible_frame_counts.get(name, 0) + 1
                )
            else:
                self.visible_frame_counts.pop(name, None)

        if not detections:
            self.empty_frame_count += 1
            if self.empty_frame_count >= STABLE_FRAMES and not self.empty_view_reported:
                self.label_pub.publish(String(data="unknown"))
                self.get_logger().info("No target color visible in the camera view")
                self.empty_view_reported = True
            return

        self.empty_frame_count = 0
        self.empty_view_reported = False
        for color, name, silhouette, u, v, area in detections:
            if self.visible_frame_counts.get(name, 0) < STABLE_FRAMES:
                continue
            try:
                depth_m = self.depth_at_pixel(depth_message, u, v)
            except (CvBridgeError, ValueError) as error:
                self.get_logger().error(f"Could not process depth image: {error}")
                continue
            if depth_m is None:
                continue

            # Back-project the pixel into the camera optical frame.
            camera_point = PointStamped()
            camera_point.header.frame_id = "rgbd_camera_optical_frame"
            # A zero stamp asks TF for its latest pose, avoiding future
            # extrapolation when a stationary joint hasn't published recently.
            camera_point.header.stamp = Time().to_msg()
            camera_point.point.x = (u - cx) * depth_m / fx
            camera_point.point.y = (v - cy) * depth_m / fy
            camera_point.point.z = depth_m
            camera_range = float(np.linalg.norm([
                camera_point.point.x,
                camera_point.point.y,
                camera_point.point.z,
            ]))

            try:
                base_point = self.tf_buffer.transform(
                    camera_point,
                    self.get_parameter("base_frame").value,
                    timeout=Duration(seconds=0.1),
                )
            except TransformException as error:
                now_ns = self.get_clock().now().nanoseconds
                if now_ns - self.last_tf_warning_ns >= REPORT_INTERVAL_NS:
                    self.get_logger().warning(
                        f"Cannot transform {name} position to base_link: {error}"
                    )
                    self.last_tf_warning_ns = now_ns
                continue

            now_ns = self.get_clock().now().nanoseconds
            if now_ns - self.last_log_times.get(name, -REPORT_INTERVAL_NS) < REPORT_INTERVAL_NS:
                continue
            self.label_pub.publish(String(data=name))
            self.position_pub.publish(base_point)
            self.get_logger().info(
                f"{name} detected at distance {camera_range:.3f} m from camera; "
                f"base_link coordinates x={base_point.point.x:.3f}, "
                f"y={base_point.point.y:.3f}, z={base_point.point.z:.3f} m "
                f"(2D silhouette: {silhouette}, pixel {u}, {v}, area {area:.0f})"
            )
            self.last_log_times[name] = now_ns


def main(args=None):
    rclpy.init(args=args)
    node = RgbdObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
