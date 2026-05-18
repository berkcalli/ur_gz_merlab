#!/usr/bin/env python3

import math

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import Image
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class PointCloudReceiver(Node):
    def __init__(self):
        super().__init__("get_object_pose")

        self.declare_parameter("point_cloud_topic", "/camera/points")
        self.declare_parameter("image_topic", "/camera/aligned_depth_to_color/image_raw")
        self.declare_parameter("sample_point_topic", "/sample_point")
        self.declare_parameter("image_window_name", "camera_image")
        self.declare_parameter("log_every_n", 30)
        self.declare_parameter("min_valid_depth", 0.05)
        self.declare_parameter("depth_search_radius_px", 8)
        self.declare_parameter("depth_debug_window_px", 20)
        self.declare_parameter("point_cloud_depth_axis", "z")

        self.point_cloud_topic = self.get_parameter("point_cloud_topic").value
        self.image_topic = self.get_parameter("image_topic").value
        self.sample_point_topic = self.get_parameter("sample_point_topic").value
        self.image_window_name = self.get_parameter("image_window_name").value
        self.log_every_n = max(1, self.get_parameter("log_every_n").value)
        self.min_valid_depth = float(self.get_parameter("min_valid_depth").value)
        self.depth_search_radius_px = max(
            0, int(self.get_parameter("depth_search_radius_px").value)
        )
        self.depth_debug_window_px = max(
            self.depth_search_radius_px,
            int(self.get_parameter("depth_debug_window_px").value),
        )
        self.point_cloud_depth_axis = (
            self.get_parameter("point_cloud_depth_axis").value.lower()
        )
        if self.point_cloud_depth_axis not in ("x", "y", "z", "range"):
            self.get_logger().warn(
                "point_cloud_depth_axis must be x, y, z, or range; using x"
            )
            self.point_cloud_depth_axis = "x"
        self.cloud_count = 0
        self.last_cloud_time = None
        self.clicked_pixel = None
        self.clicked_image_size = None
        self.latest_image_size = None
        self.image_window_ready = False
        self.unsupported_image_encodings = set()
        self.no_click_warned = False
        self.last_sample_debug = None

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        sample_point_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.cloud_sub = self.create_subscription(
            PointCloud2,
            self.point_cloud_topic,
            self.point_cloud_callback,
            qos_profile,
        )
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile,
        )
        self.sample_point_pub = self.create_publisher(
            PointStamped,
            self.sample_point_topic,
            sample_point_qos,
        )
        self.watchdog_timer = self.create_timer(5.0, self.watchdog_callback)

        self.get_logger().info(f"Waiting for PointCloud2 messages on {self.point_cloud_topic}")
        self.get_logger().info(f"Displaying click image from {self.image_topic}")
        self.get_logger().info(f"Publishing selected points on {self.sample_point_topic}")

    def image_callback(self, msg):
        image = self.image_msg_to_bgr(msg)
        if image is None:
            return

        self.latest_image_size = (msg.width, msg.height)

        if self.clicked_pixel is not None:
            cv2.drawMarker(
                image,
                self.clicked_pixel,
                (0, 255, 255),
                markerType=cv2.MARKER_CROSS,
                markerSize=20,
                thickness=2,
            )

        try:
            if not self.image_window_ready:
                cv2.namedWindow(self.image_window_name, cv2.WINDOW_AUTOSIZE)
                cv2.setMouseCallback(self.image_window_name, self.image_mouse_callback)
                self.image_window_ready = True

            cv2.imshow(self.image_window_name, image)
            cv2.waitKey(1)
        except cv2.error as exc:
            self.get_logger().error(f"OpenCV image window failed: {exc}")

    def image_msg_to_bgr(self, msg):
        if msg.encoding in ("rgb8", "bgr8"):
            image = np.frombuffer(msg.data, dtype=np.uint8)
            image = image.reshape((msg.height, msg.step))[:, :msg.width * 3]
            image = image.reshape((msg.height, msg.width, 3))
            if msg.encoding == "rgb8":
                return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            return image.copy()

        if msg.encoding in ("rgba8", "bgra8"):
            image = np.frombuffer(msg.data, dtype=np.uint8)
            image = image.reshape((msg.height, msg.step))[:, :msg.width * 4]
            image = image.reshape((msg.height, msg.width, 4))
            if msg.encoding == "rgba8":
                return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
            return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)

        if msg.encoding == "mono8":
            image = np.frombuffer(msg.data, dtype=np.uint8)
            image = image.reshape((msg.height, msg.step))[:, :msg.width]
            return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)

        if msg.encoding in ("16UC1", "mono16"):
            image = np.frombuffer(msg.data, dtype=np.uint16)
            depth = image.reshape((msg.height, msg.step // 2))[:, :msg.width].astype(np.float32)
            depth *= 0.001
            return self.depth_to_bgr(depth)

        if msg.encoding == "32FC1":
            image = np.frombuffer(msg.data, dtype=np.float32)
            depth = image.reshape((msg.height, msg.step // 4))[:, :msg.width]
            return self.depth_to_bgr(depth)

        if msg.encoding not in self.unsupported_image_encodings:
            self.unsupported_image_encodings.add(msg.encoding)
            self.get_logger().warn(f"Unsupported image encoding: {msg.encoding}")
        return None

    def depth_to_bgr(self, depth):
        finite_depth = depth[np.isfinite(depth) & (depth >= self.min_valid_depth)]
        if finite_depth.size == 0:
            return np.zeros((depth.shape[0], depth.shape[1], 3), dtype=np.uint8)

        min_depth = float(np.percentile(finite_depth, 2.0))
        max_depth = float(np.percentile(finite_depth, 98.0))
        if max_depth <= min_depth:
            max_depth = min_depth + 0.001

        invalid_mask = ~np.isfinite(depth) | (depth < self.min_valid_depth)
        normalized = np.clip((depth - min_depth) / (max_depth - min_depth), 0.0, 1.0)
        normalized[invalid_mask] = 0.0
        depth_u8 = (255.0 * (1.0 - normalized)).astype(np.uint8)
        depth_u8[invalid_mask] = 0

        colorized = cv2.applyColorMap(depth_u8, cv2.COLORMAP_TURBO)
        colorized[invalid_mask] = (32, 32, 32)
        return colorized

    def image_mouse_callback(self, event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN:
            return

        self.clicked_pixel = (x, y)
        self.clicked_image_size = self.latest_image_size
        self.get_logger().info(
            f"Clicked image pixel: u={x}, v={y}"
        )

    def point_cloud_callback(self, msg):
        self.cloud_count += 1
        self.last_cloud_time = self.get_clock().now()

        if self.cloud_count == 1:
            fields = ", ".join(field.name for field in msg.fields)
            self.get_logger().info(
                f"Received point cloud: frame={msg.header.frame_id}, "
                f"width={msg.width}, height={msg.height}, fields=[{fields}]"
            )
            self.get_logger().info(
                f"Using point_cloud_depth_axis={self.point_cloud_depth_axis} "
                "to reject invalid clicked points."
            )

        if self.clicked_pixel is None and self.cloud_count % self.log_every_n != 0:
            return

        sample_point = self.get_sample_point(msg)
        if sample_point is None:
            if self.clicked_pixel is not None:
                self.get_logger().warn(
                    f"Cloud #{self.cloud_count}: no finite XYZ point at clicked pixel. "
                    f"{self.format_sample_debug()}"
                )
            return

        x, y, z, frame_id = sample_point
        self.publish_sample_point(x, y, z, frame_id)
        self.clicked_pixel = None
        self.clicked_image_size = None
        self.no_click_warned = False
        if self.cloud_count % self.log_every_n == 0:
            self.get_logger().info(
                f"Cloud #{self.cloud_count}: selected XYZ in {frame_id}: "
                f"x={x:.3f}, y={y:.3f}, z={z:.3f} "
                f"(validated with point_cloud_depth_axis={self.point_cloud_depth_axis}). "
                "Cleared clicked pixel; waiting for a new click."
            )

    def publish_sample_point(self, x, y, z, frame_id):
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.point.x = x
        msg.point.y = y
        msg.point.z = z
        self.sample_point_pub.publish(msg)

    def get_sample_point(self, msg):
        if msg.width == 0 or msg.height == 0:
            return None

        if self.clicked_pixel is None:
            if not self.no_click_warned:
                self.no_click_warned = True
                self.get_logger().warn("No image pixel clicked yet")
            return None

        clicked_u, clicked_v = self.clicked_pixel
        u, v = clicked_u, clicked_v
        if self.clicked_image_size is not None:
            image_width, image_height = self.clicked_image_size
            u = round(u * (msg.width - 1) / max(1, image_width - 1))
            v = round(v * (msg.height - 1) / max(1, image_height - 1))

        self.last_sample_debug = {
            "clicked_pixel": (clicked_u, clicked_v),
            "mapped_pixel": (u, v),
            "image_size": self.clicked_image_size,
            "cloud_size": (msg.width, msg.height),
            "frame_id": msg.header.frame_id,
            "search_radius": self.depth_search_radius_px,
            "debug_window": self.depth_debug_window_px,
            "reason": "not sampled yet",
        }

        if u < 0 or v < 0 or u >= msg.width or v >= msg.height:
            self.last_sample_debug["reason"] = "mapped pixel outside point cloud"
            return None

        return self.read_xyz_near_pixel(msg, u, v)

    def read_xyz_near_pixel(self, msg, u, v):
        points = point_cloud2.read_points(
            msg,
            field_names=("x", "y", "z"),
            skip_nans=False,
        )

        for radius in range(self.depth_search_radius_px + 1):
            for candidate_u, candidate_v in self.pixel_ring(u, v, radius):
                if (
                    candidate_u < 0
                    or candidate_v < 0
                    or candidate_u >= msg.width
                    or candidate_v >= msg.height
                ):
                    continue

                index = candidate_v * msg.width + candidate_u
                if index >= len(points):
                    continue

                x, y, z = self.extract_xyz(points[index])
                if not all(math.isfinite(value) for value in (x, y, z)):
                    continue
                if self.is_zero_or_invalid_depth(x, y, z, msg.header.frame_id):
                    continue

                if candidate_u != u or candidate_v != v:
                    self.get_logger().warn(
                        "Clicked pixel had no valid depth; using nearest valid "
                        f"pixel u={candidate_u}, v={candidate_v} "
                        f"within {radius} px of clicked u={u}, v={v}"
                    )

                return x, y, z, msg.header.frame_id

        self.last_sample_debug.update(
            self.depth_window_summary(points, msg, u, v, self.depth_debug_window_px)
        )
        self.last_sample_debug["reason"] = "no valid depth in search radius"
        return None

    def depth_window_summary(self, points, msg, u, v, radius):
        finite = 0
        zero = 0
        too_close = 0
        valid = 0
        total = 0
        exact_xyz = None
        exact_reason = "outside point cloud"

        for candidate_v in range(max(0, v - radius), min(msg.height, v + radius + 1)):
            for candidate_u in range(max(0, u - radius), min(msg.width, u + radius + 1)):
                index = candidate_v * msg.width + candidate_u
                if index >= len(points):
                    continue

                total += 1
                x, y, z = self.extract_xyz(points[index])
                if candidate_u == u and candidate_v == v:
                    exact_xyz = (x, y, z)

                if not all(math.isfinite(value) for value in (x, y, z)):
                    if candidate_u == u and candidate_v == v:
                        exact_reason = "non-finite"
                    continue

                finite += 1
                if abs(x) < 1e-9 and abs(y) < 1e-9 and abs(z) < 1e-9:
                    zero += 1
                    if candidate_u == u and candidate_v == v:
                        exact_reason = "zero xyz"
                    continue

                if self.is_too_close_or_invalid_range(x, y, z, msg.header.frame_id):
                    too_close += 1
                    if candidate_u == u and candidate_v == v:
                        exact_reason = "below min_valid_depth"
                    continue

                valid += 1
                if candidate_u == u and candidate_v == v:
                    exact_reason = "valid"

        return {
            "window_total": total,
            "window_finite": finite,
            "window_zero": zero,
            "window_too_close": too_close,
            "window_valid": valid,
            "exact_xyz": exact_xyz,
            "exact_reason": exact_reason,
        }

    @staticmethod
    def pixel_ring(center_u, center_v, radius):
        if radius == 0:
            yield center_u, center_v
            return

        offsets = []
        for du in range(-radius, radius + 1):
            offsets.append((du, -radius))
            offsets.append((du, radius))
        for dv in range(-radius + 1, radius):
            offsets.append((-radius, dv))
            offsets.append((radius, dv))

        offsets.sort(key=lambda item: item[0] * item[0] + item[1] * item[1])
        for du, dv in offsets:
            yield center_u + du, center_v + dv

    def is_zero_or_invalid_depth(self, x, y, z, frame_id):
        if abs(x) < 1e-9 and abs(y) < 1e-9 and abs(z) < 1e-9:
            return True

        return self.is_too_close_or_invalid_range(x, y, z, frame_id)

    def is_too_close_or_invalid_range(self, x, y, z, frame_id):
        if self.point_cloud_depth_axis == "x":
            return x < self.min_valid_depth
        if self.point_cloud_depth_axis == "y":
            return y < self.min_valid_depth
        if self.point_cloud_depth_axis == "z":
            return z < self.min_valid_depth

        return math.sqrt(x * x + y * y + z * z) < self.min_valid_depth

    def format_sample_debug(self):
        if not self.last_sample_debug:
            return "No sample debug data available."

        debug = self.last_sample_debug
        exact_xyz = debug.get("exact_xyz")
        if exact_xyz is None:
            exact_text = "exact_xyz=None"
        else:
            exact_text = (
                "exact_xyz="
                f"({exact_xyz[0]:.4f}, {exact_xyz[1]:.4f}, {exact_xyz[2]:.4f})"
            )

        return (
            f"reason={debug.get('reason')}; "
            f"clicked_pixel={debug.get('clicked_pixel')}; "
            f"mapped_pixel={debug.get('mapped_pixel')}; "
            f"image_size={debug.get('image_size')}; "
            f"cloud_size={debug.get('cloud_size')}; "
            f"frame={debug.get('frame_id')}; "
            f"search_radius={debug.get('search_radius')} px; "
            f"debug_window={debug.get('debug_window')} px; "
            f"{exact_text}; "
            f"exact_reason={debug.get('exact_reason')}; "
            f"window_valid={debug.get('window_valid')}; "
            f"window_finite={debug.get('window_finite')}; "
            f"window_zero={debug.get('window_zero')}; "
            f"window_too_close={debug.get('window_too_close')}; "
            f"window_total={debug.get('window_total')}"
        )

    def iter_xyz_points(self, msg):
        points = point_cloud2.read_points(
            msg,
            field_names=("x", "y", "z"),
            skip_nans=True,
        )

        for point in points:
            x, y, z = self.extract_xyz(point)
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                yield x, y, z

    @staticmethod
    def extract_xyz(point):
        try:
            return float(point["x"]), float(point["y"]), float(point["z"])
        except (IndexError, TypeError, ValueError):
            return float(point[0]), float(point[1]), float(point[2])

    def watchdog_callback(self):
        if self.cloud_count == 0:
            self.get_logger().warn(
                f"No point clouds received yet on {self.point_cloud_topic}. "
                "Check that the RealSense pointcloud filter is enabled and the topic name matches."
            )


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudReceiver()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
