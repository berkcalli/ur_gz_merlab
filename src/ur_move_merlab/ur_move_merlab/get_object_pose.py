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
        self.declare_parameter("image_topic", "/camera/image")
        self.declare_parameter("sample_point_topic", "/sample_point")
        self.declare_parameter("image_window_name", "camera_image")
        self.declare_parameter("log_every_n", 30)

        self.point_cloud_topic = self.get_parameter("point_cloud_topic").value
        self.image_topic = self.get_parameter("image_topic").value
        self.sample_point_topic = self.get_parameter("sample_point_topic").value
        self.image_window_name = self.get_parameter("image_window_name").value
        self.log_every_n = max(1, self.get_parameter("log_every_n").value)
        self.cloud_count = 0
        self.last_cloud_time = None
        self.clicked_pixel = None
        self.clicked_image_size = None
        self.latest_image_size = None
        self.image_window_ready = False
        self.unsupported_image_encodings = set()
        self.no_click_warned = False

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        sample_point_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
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
        self.get_logger().info(f"Displaying camera images from {self.image_topic}")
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
        image = np.frombuffer(msg.data, dtype=np.uint8)

        if msg.encoding in ("rgb8", "bgr8"):
            image = image.reshape((msg.height, msg.step))[:, :msg.width * 3]
            image = image.reshape((msg.height, msg.width, 3))
            if msg.encoding == "rgb8":
                return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            return image.copy()

        if msg.encoding in ("rgba8", "bgra8"):
            image = image.reshape((msg.height, msg.step))[:, :msg.width * 4]
            image = image.reshape((msg.height, msg.width, 4))
            if msg.encoding == "rgba8":
                return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
            return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)

        if msg.encoding == "mono8":
            image = image.reshape((msg.height, msg.step))[:, :msg.width]
            return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)

        if msg.encoding not in self.unsupported_image_encodings:
            self.unsupported_image_encodings.add(msg.encoding)
            self.get_logger().warn(f"Unsupported image encoding: {msg.encoding}")
        return None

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
                "For this Gazebo point cloud frame, x is the forward/depth axis; "
                "z is not optical depth and may be negative."
            )

        if self.cloud_count % self.log_every_n != 0:
            return

        sample_point = self.get_sample_point(msg)
        if sample_point is None:
            if self.clicked_pixel is not None:
                self.get_logger().warn(
                    f"Cloud #{self.cloud_count}: no finite XYZ point at clicked pixel"
                )
            return

        x, y, z, frame_id = sample_point
        self.publish_sample_point(x, y, z, frame_id)
        if self.cloud_count % self.log_every_n == 0:
            self.get_logger().info(
                f"Cloud #{self.cloud_count}: selected XYZ in {frame_id}: "
                f"x={x:.3f}, y={y:.3f}, z={z:.3f} "
                f"(Gazebo camera depth is x={x:.3f}, not z)"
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

        u, v = self.clicked_pixel
        if self.clicked_image_size is not None:
            image_width, image_height = self.clicked_image_size
            u = round(u * (msg.width - 1) / max(1, image_width - 1))
            v = round(v * (msg.height - 1) / max(1, image_height - 1))

        if u < 0 or v < 0 or u >= msg.width or v >= msg.height:
            return None

        return self.read_xyz_at_pixel(msg, u, v)

    def read_xyz_at_pixel(self, msg, u, v):
        points = point_cloud2.read_points(
            msg,
            field_names=("x", "y", "z"),
            skip_nans=False,
        )
        index = v * msg.width + u
        if index >= len(points):
            return None

        x, y, z = self.extract_xyz(points[index])
        if not all(math.isfinite(value) for value in (x, y, z)):
            return None

        return x, y, z, msg.header.frame_id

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
                "Check that the Gazebo point cloud topic is bridged to ROS."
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
