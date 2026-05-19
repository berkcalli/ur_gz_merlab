import math
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Quaternion
from geometry_msgs.msg import TransformStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import DurabilityPolicy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from rclpy.duration import Duration as RclpyDuration
from sensor_msgs.msg import Image
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformBroadcaster
from tf2_ros import TransformException
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray

from ur_move_merlab.pick_and_lift_pc_processing import apply_transform_to_points
from ur_move_merlab.pick_and_lift_pc_processing import cluster_points_xy
from ur_move_merlab.pick_and_lift_pc_processing import fit_major_plane
from ur_move_merlab.pick_and_lift_pc_processing import image_msg_to_bgr
from ur_move_merlab.pick_and_lift_pc_processing import make_grasp_from_cluster
from ur_move_merlab.pick_and_lift_pc_processing import point_cloud_to_xyz_uv_array
from ur_move_merlab.pick_and_lift_pc_processing import quaternion_to_matrix
from ur_move_merlab.pick_and_lift_pc_processing import voxel_downsample
from ur_move_merlab.real_click_pick_place import RealClickPickPlace


class RealPointCloudPickPlace(RealClickPickPlace):
    def __init__(self, node_name="real_pc_pick_place"):
        super().__init__(node_name)
        self.declare_parameter("point_cloud_topic", "/camera/camera/depth/color/points")
        self.declare_parameter("image_topic", "/camera/camera/color/image_raw")
        self.declare_parameter("cloud_timeout_sec", 30.0)
        self.declare_parameter("pipeline_start_delay_sec", 8.0)
        self.declare_parameter("max_objects", 0)
        self.declare_parameter("auto_start", True)
        self.declare_parameter("clear_cloud_before_detection", True)
        self.declare_parameter("voxel_leaf_size", 0.006)
        self.declare_parameter("ransac_iterations", 180)
        self.declare_parameter("plane_distance_threshold", 0.012)
        self.declare_parameter("object_min_height", 0.015)
        self.declare_parameter("object_max_height", 0.35)
        self.declare_parameter("cluster_tolerance", 0.045)
        self.declare_parameter("min_cluster_points", 35)
        self.declare_parameter("max_cluster_points", 12000)
        self.declare_parameter("top_surface_thickness", 0.025)
        self.declare_parameter("min_top_surface_points", 20)
        self.declare_parameter(
            "gripper_closing_axis",
            "+y",
            ParameterDescriptor(dynamic_typing=True),
        )
        self.declare_parameter("table_min_x", -0.85)
        self.declare_parameter("table_max_x", 0.15)
        self.declare_parameter("table_min_y", -0.45)
        self.declare_parameter("table_max_y", 0.45)
        self.declare_parameter("display_grasp", True)
        self.declare_parameter("display_grasp_wait_sec", 0.1)
        self.declare_parameter("display_window_name", "real_pc_pick_place_grasp")
        self.declare_parameter("display_plane_debug", True)
        self.declare_parameter("display_plane_debug_wait_sec", 0.1)
        self.declare_parameter("display_plane_window_name", "real_pc_pick_place_plane")
        self.declare_parameter("publish_grasp_markers", True)
        self.declare_parameter("grasp_marker_topic", "/real_pc_pick_place/grasp_markers")
        self.declare_parameter("grasp_marker_scale", 0.035)
        self.declare_parameter("publish_camera_tf_for_rviz", True)
        self.declare_parameter("camera_tf_child_frame", "camera_depth_optical_frame")
        self.declare_parameter("camera_tf_publish_period_sec", 0.05)
        self.declare_parameter("use_detected_grasp_orientation", True)
        self.declare_parameter("minimize_symmetric_grasp_rotation", True)
        self.declare_parameter("camera_depth_z_offset", 0.2)

        self.point_cloud_topic = self.get_parameter("point_cloud_topic").value
        self.image_topic = self.get_parameter("image_topic").value
        self.cloud_timeout_sec = float(self.get_parameter("cloud_timeout_sec").value)
        self.pipeline_start_delay_sec = float(
            self.get_parameter("pipeline_start_delay_sec").value
        )
        self.max_objects = int(self.get_parameter("max_objects").value)
        self.auto_start = self.get_parameter("auto_start").value
        self.clear_cloud_before_detection = self.get_parameter(
            "clear_cloud_before_detection"
        ).value
        self.voxel_leaf_size = float(self.get_parameter("voxel_leaf_size").value)
        self.ransac_iterations = int(self.get_parameter("ransac_iterations").value)
        self.plane_distance_threshold = float(
            self.get_parameter("plane_distance_threshold").value
        )
        self.object_min_height = float(self.get_parameter("object_min_height").value)
        self.object_max_height = float(self.get_parameter("object_max_height").value)
        self.cluster_tolerance = float(self.get_parameter("cluster_tolerance").value)
        self.min_cluster_points = int(self.get_parameter("min_cluster_points").value)
        self.max_cluster_points = int(self.get_parameter("max_cluster_points").value)
        self.top_surface_thickness = float(
            self.get_parameter("top_surface_thickness").value
        )
        self.min_top_surface_points = int(
            self.get_parameter("min_top_surface_points").value
        )
        self.gripper_closing_axis = normalize_gripper_closing_axis(
            self.get_parameter("gripper_closing_axis").value
        )
        self.table_min_x = float(self.get_parameter("table_min_x").value)
        self.table_max_x = float(self.get_parameter("table_max_x").value)
        self.table_min_y = float(self.get_parameter("table_min_y").value)
        self.table_max_y = float(self.get_parameter("table_max_y").value)
        self.display_grasp = self.get_parameter("display_grasp").value
        self.display_grasp_wait_sec = float(
            self.get_parameter("display_grasp_wait_sec").value
        )
        self.display_window_name = self.get_parameter("display_window_name").value
        self.display_plane_debug = self.get_parameter("display_plane_debug").value
        self.display_plane_debug_wait_sec = float(
            self.get_parameter("display_plane_debug_wait_sec").value
        )
        self.display_plane_window_name = self.get_parameter(
            "display_plane_window_name"
        ).value
        self.publish_grasp_markers = self.get_parameter("publish_grasp_markers").value
        self.grasp_marker_topic = self.get_parameter("grasp_marker_topic").value
        self.grasp_marker_scale = float(
            self.get_parameter("grasp_marker_scale").value
        )
        self.publish_camera_tf_for_rviz = self.get_parameter(
            "publish_camera_tf_for_rviz"
        ).value
        self.camera_tf_child_frame = self.get_parameter("camera_tf_child_frame").value
        self.camera_tf_publish_period_sec = float(
            self.get_parameter("camera_tf_publish_period_sec").value
        )
        self.use_detected_grasp_orientation = self.get_parameter(
            "use_detected_grasp_orientation"
        ).value
        self.minimize_symmetric_grasp_rotation = self.get_parameter(
            "minimize_symmetric_grasp_rotation"
        ).value
        self.camera_depth_z_offset = float(
            self.get_parameter("camera_depth_z_offset").value
        )

        self.latest_cloud = None
        self.latest_image = None
        self.unsupported_image_encodings = set()
        self.completed_objects = 0
        self.pipeline_timer = None
        self.grasp_marker_pub = None
        self.camera_tf_broadcaster = None
        self.camera_tf_timer = None

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.cloud_sub = self.create_subscription(
            PointCloud2,
            self.point_cloud_topic,
            self.point_cloud_callback,
            qos_profile,
            callback_group=self._cb_group,
        )
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile,
            callback_group=self._cb_group,
        )
        if self.publish_grasp_markers:
            marker_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self.grasp_marker_pub = self.create_publisher(
                MarkerArray,
                self.grasp_marker_topic,
                marker_qos,
            )
        if self.publish_camera_tf_for_rviz:
            self.camera_tf_broadcaster = TransformBroadcaster(self)
            self.camera_tf_timer = self.create_timer(
                self.camera_tf_publish_period_sec,
                self.publish_camera_tf_for_rviz_callback,
                callback_group=self._cb_group,
            )

        self.get_logger().info(f"Waiting for point clouds on {self.point_cloud_topic}")
        if self.display_grasp:
            self.get_logger().info(f"Displaying detected grasps from {self.image_topic}")
        if self.display_plane_debug:
            self.get_logger().info(
                f"Displaying point-cloud plane debug from {self.image_topic}"
            )
        if self.publish_grasp_markers:
            self.get_logger().info(
                f"Publishing RViz grasp markers on {self.grasp_marker_topic}"
            )
        if self.publish_camera_tf_for_rviz:
            self.get_logger().info(
                "Publishing RViz camera TF from live TCP pose to "
                f"{self.camera_tf_child_frame}"
            )

        if self.auto_start:
            self.pipeline_timer = self.create_timer(
                self.pipeline_start_delay_sec,
                self.pipeline_timer_callback,
                callback_group=self._cb_group,
            )
            self.get_logger().info(
                "Point-cloud pick-place scheduled: "
                f"delay={self.pipeline_start_delay_sec:.1f} sec, "
                f"max_objects={self.max_objects_label()}"
            )

    def point_cloud_callback(self, msg):
        self.latest_cloud = msg

    def image_callback(self, msg):
        image = image_msg_to_bgr(msg, self.unsupported_image_encodings)
        if image is not None:
            self.latest_image = image

    def publish_camera_tf_for_rviz_callback(self):
        if self.camera_tf_broadcaster is None:
            return
        if self._last_tcp_pose is None:
            return
        if len(self.camera_offset_xyzrpy) != 6:
            return

        child_frame = self.camera_tf_child_frame
        if self.latest_cloud is not None and self.latest_cloud.header.frame_id:
            child_frame = self.latest_cloud.header.frame_id
        if not child_frame:
            return

        transform = self.make_camera_tf_from_tcp_pose(
            self._last_tcp_pose,
            child_frame,
        )
        if transform is not None:
            self.camera_tf_broadcaster.sendTransform(transform)

    def make_camera_tf_from_tcp_pose(self, tcp_pose, child_frame):
        camera_x, camera_y, camera_z, camera_roll, camera_pitch, camera_yaw = (
            self.camera_offset_xyzrpy
        )
        tcp_q = (
            tcp_pose.pose.orientation.x,
            tcp_pose.pose.orientation.y,
            tcp_pose.pose.orientation.z,
            tcp_pose.pose.orientation.w,
        )
        tcp_rotation = quaternion_to_matrix(tcp_q)
        tcp_translation = np.array(
            [
                tcp_pose.pose.position.x,
                tcp_pose.pose.position.y,
                tcp_pose.pose.position.z,
            ],
            dtype=float,
        )
        camera_rotation = rpy_matrix(camera_roll, camera_pitch, camera_yaw)
        camera_translation = np.array([camera_x, camera_y, camera_z], dtype=float)
        depth_shift = np.array([0.0, 0.0, -self.camera_depth_z_offset], dtype=float)

        total_rotation = tcp_rotation @ camera_rotation
        total_translation = tcp_translation + tcp_rotation @ (
            camera_translation + camera_rotation @ depth_shift
        )
        q = matrix_to_quaternion(total_rotation)

        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = tcp_pose.header.frame_id or self.target_frame
        transform.child_frame_id = child_frame
        transform.transform.translation.x = float(total_translation[0])
        transform.transform.translation.y = float(total_translation[1])
        transform.transform.translation.z = float(total_translation[2])
        transform.transform.rotation.x = q[0]
        transform.transform.rotation.y = q[1]
        transform.transform.rotation.z = q[2]
        transform.transform.rotation.w = q[3]
        return transform

    def pipeline_timer_callback(self):
        if self.executing:
            return
        if self.pipeline_timer is not None:
            self.pipeline_timer.cancel()

        self.executing = True
        try:
            self.run_pick_place_until_empty()
        finally:
            self.executing = False

    def run_pick_place_until_empty(self):
        while rclpy.ok():
            if self.max_objects > 0 and self.completed_objects >= self.max_objects:
                self.get_logger().info(
                    "Point-cloud pick-place complete: "
                    f"{self.completed_objects} objects"
                )
                return

            if self.clear_cloud_before_detection:
                self.latest_cloud = None
            candidate = self.find_best_grasp_candidate()
            if candidate is None:
                self.get_logger().warn(
                    "No point-cloud grasp candidate found; stopping cyclic pick-place "
                    f"after {self.completed_objects} completed objects"
                )
                return

            if not self.execute_grasp_candidate(candidate):
                self.get_logger().error("Point-cloud pick-place cycle failed")
                return

            self.completed_objects += 1
            self.completed = True
            self.get_logger().info(
                f"Completed point-cloud pick-place cycle {self.completed_objects}; "
                "searching for another object"
            )

    def max_objects_label(self):
        if self.max_objects <= 0:
            return "unlimited"
        return str(self.max_objects)

    def wait_for_cloud(self):
        deadline = time.monotonic() + self.cloud_timeout_sec
        while rclpy.ok() and self.latest_cloud is None:
            if time.monotonic() >= deadline:
                self.get_logger().error(
                    f"No point cloud received on {self.point_cloud_topic}"
                )
                return None
            time.sleep(0.05)
        return self.latest_cloud

    def find_best_grasp_candidate(self):
        cloud = self.wait_for_cloud()
        if cloud is None:
            return None

        points, pixels = point_cloud_to_xyz_uv_array(cloud)
        if points.shape[0] < self.min_cluster_points:
            self.get_logger().error(
                f"Point cloud has too few finite points: {points.shape[0]}"
            )
            return None

        points = self.transform_cloud_points(points, cloud.header.frame_id)
        if points is None:
            return None

        points, pixels = voxel_downsample(points, self.voxel_leaf_size, pixels)
        table_mask = self.points_in_table_bounds(points)
        points = points[table_mask]
        pixels = pixels[table_mask]
        if points.shape[0] < self.min_cluster_points:
            self.get_logger().error(
                "Too few point-cloud samples inside configured table bounds: "
                f"{points.shape[0]}"
            )
            return None

        plane = fit_major_plane(
            points,
            self.ransac_iterations,
            self.plane_distance_threshold,
        )
        if plane is None:
            self.get_logger().error("Could not identify a dominant plane")
            return None

        normal, offset, inlier_count = plane
        if np.dot(normal, np.array([0.0, 0.0, 1.0])) < 0.0:
            normal = -normal
            offset = -offset

        signed_distances = points @ normal + offset
        plane_mask = np.abs(signed_distances) < self.plane_distance_threshold
        object_mask = (
            (signed_distances > self.object_min_height)
            & (signed_distances < self.object_max_height)
        )
        self.display_plane_segmentation_debug(
            pixels,
            plane_mask,
            object_mask,
            signed_distances,
            inlier_count,
        )
        object_points = points[object_mask]
        object_heights = signed_distances[object_mask]
        object_pixels = pixels[object_mask]
        if object_points.shape[0] < self.min_cluster_points:
            self.get_logger().error(
                "No object points found above the dominant plane "
                f"(plane inliers={inlier_count})"
            )
            return None

        clusters = cluster_points_xy(
            object_points,
            self.cluster_tolerance,
            self.min_cluster_points,
            self.max_cluster_points,
        )
        if not clusters:
            self.get_logger().error("No object clusters found on the dominant plane")
            return None

        grasp_candidates = []
        for cluster_indices in clusters:
            candidate = make_grasp_from_cluster(
                object_points[cluster_indices],
                object_heights[cluster_indices],
                object_pixels[cluster_indices],
                normal,
                offset,
                self.top_surface_thickness,
                self.min_top_surface_points,
                self._motion_frame,
                self.gripper_closing_axis,
            )
            if candidate is not None:
                candidate["plane_normal"] = normal
                grasp_candidates.append(candidate)

        if not grasp_candidates:
            self.get_logger().error("No cluster had enough top-surface points for PCA")
            return None

        grasp_candidates.sort(key=lambda candidate: candidate["score"], reverse=True)
        best = grasp_candidates[0]
        pose = best["pose"].pose.position
        self.get_logger().info(
            "Selected point-cloud grasp: "
            f"candidates={len(grasp_candidates)}, "
            f"top_points={best['top_point_count']}, "
            f"center=({pose.x:.3f}, {pose.y:.3f}, {pose.z:.3f}), "
            f"height={best['height_above_table']:.3f}, "
            f"short_extent={best['short_extent']:.3f}, "
            f"long_extent={best['long_extent']:.3f}, "
            f"closing_axis={best['gripper_closing_axis']}"
        )
        self.publish_grasp_marker_array(best)
        self.display_detected_grasp(best)
        return best

    def display_plane_segmentation_debug(
        self,
        pixels,
        plane_mask,
        object_mask,
        signed_distances,
        inlier_count,
    ):
        if not self.display_plane_debug:
            return
        if self.latest_image is None:
            self.get_logger().warn(
                "No camera image received yet; cannot draw plane debug"
            )
            return

        image = self.latest_image.copy()
        height, width = image.shape[:2]
        plane_pixels = pixels[plane_mask]
        object_pixels = pixels[object_mask]
        rejected_above_mask = signed_distances >= self.object_max_height
        near_object_mask = (
            (signed_distances > 0.0)
            & (signed_distances <= self.object_min_height)
            & ~plane_mask
        )

        draw_pixel_points(image, pixels[plane_mask], (0, 180, 0), width, height)
        draw_pixel_points(
            image, pixels[near_object_mask], (0, 200, 255), width, height
        )
        draw_pixel_points(
            image, pixels[rejected_above_mask], (180, 0, 180), width, height
        )
        draw_pixel_points(image, object_pixels, (0, 0, 255), width, height, radius=2)

        lines = [
            f"plane inliers: {inlier_count}",
            f"object points: {object_pixels.shape[0]}",
            f"green=plane, red=object height {self.object_min_height:.3f}-{self.object_max_height:.3f}m",
            f"yellow=above plane but below min height, magenta=above max height",
        ]
        draw_status_box(image, lines)

        if plane_pixels.shape[0] >= 3:
            hull = cv2.convexHull(plane_pixels.astype(np.float32)).astype(np.int32)
            cv2.polylines(
                image, [hull], isClosed=True, color=(0, 255, 0), thickness=2
            )

        try:
            cv2.imshow(self.display_plane_window_name, image)
            deadline = time.monotonic() + self.display_plane_debug_wait_sec
            while rclpy.ok() and time.monotonic() < deadline:
                cv2.waitKey(30)
                time.sleep(0.03)
        except cv2.error as exc:
            self.get_logger().warn(
                f"Could not display OpenCV plane debug window: {exc}"
            )

    def publish_grasp_marker_array(self, candidate):
        if self.grasp_marker_pub is None:
            return

        pose = candidate["pose"].pose
        frame_id = candidate["pose"].header.frame_id or self._motion_frame
        stamp = self.get_clock().now().to_msg()
        markers = [delete_all_marker(frame_id, stamp)]
        marker_id = 1

        center = np.array(
            [pose.position.x, pose.position.y, pose.position.z],
            dtype=float,
        )
        hover = center + np.array([0.0, 0.0, self.grasp_offset_z + self.approach_offset_z])
        grasp = center + np.array([0.0, 0.0, self.grasp_offset_z])
        lift = center + np.array([0.0, 0.0, self.grasp_offset_z + self.lift_distance_z])

        markers.append(
            sphere_marker(
                frame_id,
                stamp,
                marker_id,
                "grasp_points",
                center,
                self.grasp_marker_scale,
                (1.0, 0.55, 0.0, 1.0),
            )
        )
        marker_id += 1

        finger_points = candidate.get("finger_points")
        if finger_points is not None and finger_points.shape[0] >= 2:
            first = np.asarray(finger_points[0], dtype=float)
            second = np.asarray(finger_points[1], dtype=float)
            markers.append(
                line_marker(
                    frame_id,
                    stamp,
                    marker_id,
                    "grasp_fingers",
                    [first, second],
                    0.01,
                    (1.0, 0.0, 1.0, 1.0),
                )
            )
            marker_id += 1
            for point in (first, second):
                markers.append(
                    sphere_marker(
                        frame_id,
                        stamp,
                        marker_id,
                        "grasp_fingers",
                        point,
                        self.grasp_marker_scale,
                        (1.0, 0.0, 1.0, 1.0),
                    )
                )
                marker_id += 1

        markers.append(
            line_marker(
                frame_id,
                stamp,
                marker_id,
                "tcp_path",
                [hover, grasp, lift],
                0.012,
                (0.1, 0.45, 1.0, 1.0),
            )
        )
        marker_id += 1

        for name, point, color in (
            ("hover", hover, (0.1, 0.45, 1.0, 1.0)),
            ("grasp_tcp", grasp, (1.0, 0.1, 0.1, 1.0)),
            ("lift", lift, (0.0, 0.8, 0.2, 1.0)),
        ):
            markers.append(
                sphere_marker(
                    frame_id,
                    stamp,
                    marker_id,
                    name,
                    point,
                    self.grasp_marker_scale * 0.8,
                    color,
                )
            )
            marker_id += 1

        markers.append(
            text_marker(
                frame_id,
                stamp,
                marker_id,
                "grasp_label",
                center + np.array([0.0, 0.0, 0.08]),
                "PC grasp center",
            )
        )
        self.grasp_marker_pub.publish(MarkerArray(markers=markers))

    def points_in_table_bounds(self, points):
        return (
            (points[:, 0] >= self.table_min_x)
            & (points[:, 0] <= self.table_max_x)
            & (points[:, 1] >= self.table_min_y)
            & (points[:, 1] <= self.table_max_y)
        )

    def transform_cloud_points(self, points, source_frame):
        if self.use_robot_pose_for_camera:
            return self.transform_cloud_points_with_robot_pose(points, source_frame)

        if not source_frame or source_frame == self.target_frame:
            self._motion_frame = self.target_frame
            return points

        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                Time(),
                timeout=RclpyDuration(seconds=self.camera_to_robot_tf_timeout_sec),
            )
        except TransformException as exc:
            self.get_logger().error(
                f"Could not transform cloud from {source_frame} to {self.target_frame}: {exc}"
            )
            return None
        self._motion_frame = self.target_frame
        return apply_transform_to_points(points, transform)

    def transform_cloud_points_with_robot_pose(self, points, source_frame):
        if source_frame == self.target_frame:
            self._motion_frame = self.target_frame
            return points

        if len(self.camera_offset_xyzrpy) != 6:
            self.get_logger().error(
                "camera_offset_xyzrpy must have 6 values: [x, y, z, roll, pitch, yaw]"
            )
            return None

        tcp_pose = self.wait_for_tcp_pose()
        if tcp_pose is None:
            return None

        camera_x, camera_y, camera_z, camera_roll, camera_pitch, camera_yaw = (
            self.camera_offset_xyzrpy
        )
        points_in_camera = np.array(points, dtype=float, copy=True)
        points_in_camera[:, 2] -= self.camera_depth_z_offset
        camera_rotation = rpy_matrix(camera_roll, camera_pitch, camera_yaw)
        points_in_tcp = points_in_camera @ camera_rotation.T
        points_in_tcp += np.array([camera_x, camera_y, camera_z])

        tcp_q = (
            tcp_pose.pose.orientation.x,
            tcp_pose.pose.orientation.y,
            tcp_pose.pose.orientation.z,
            tcp_pose.pose.orientation.w,
        )
        tcp_rotation = quaternion_to_matrix(tcp_q)
        tcp_translation = np.array(
            [
                tcp_pose.pose.position.x,
                tcp_pose.pose.position.y,
                tcp_pose.pose.position.z,
            ]
        )
        self._motion_frame = tcp_pose.header.frame_id or self.target_frame
        return points_in_tcp @ tcp_rotation.T + tcp_translation

    def display_detected_grasp(self, candidate):
        if not self.display_grasp:
            return
        if self.latest_image is None:
            self.get_logger().warn("No camera image received yet; cannot draw grasp")
            return

        image = self.latest_image.copy()
        top_pixels = candidate.get("top_pixels")
        if top_pixels is not None and top_pixels.shape[0] >= 3:
            draw_grasp_overlay(image, candidate)
        try:
            cv2.imshow(self.display_window_name, image)
            deadline = time.monotonic() + self.display_grasp_wait_sec
            while rclpy.ok() and time.monotonic() < deadline:
                cv2.waitKey(30)
                time.sleep(0.03)
        except cv2.error as exc:
            self.get_logger().warn(f"Could not display OpenCV grasp window: {exc}")

    def execute_grasp_candidate(self, candidate):
        pose = candidate["pose"]
        point = (
            pose.pose.position.x,
            pose.pose.position.y,
            pose.pose.position.z,
        )
        if self.enforce_workspace_bounds and not self.point_in_workspace(point):
            self.get_logger().error(
                "Detected grasp is outside workspace bounds in "
                f"{self._motion_frame}: x={point[0]:.3f}, y={point[1]:.3f}, z={point[2]:.3f}"
            )
            return False

        if self.use_detected_grasp_orientation:
            return self.execute_pick_place_with_pose(pose)
        return self.execute_pick_place(point)

    def execute_pick_place_with_pose(self, detected_grasp_pose):
        point = (
            detected_grasp_pose.pose.position.x,
            detected_grasp_pose.pose.position.y,
            detected_grasp_pose.pose.position.z,
        )
        q = self.closest_symmetric_grasp_orientation(
            detected_grasp_pose.pose.orientation
        )

        grasp_pose = PoseStamped()
        grasp_pose.header.frame_id = self._motion_frame
        grasp_pose.pose.position.x = point[0]
        grasp_pose.pose.position.y = point[1]
        grasp_pose.pose.position.z = point[2] + self.grasp_offset_z
        grasp_pose.pose.orientation = q

        hover_pose = PoseStamped()
        hover_pose.header.frame_id = self._motion_frame
        hover_pose.pose.position.x = point[0]
        hover_pose.pose.position.y = point[1]
        hover_pose.pose.position.z = point[2] + self.grasp_offset_z + self.approach_offset_z
        hover_pose.pose.orientation = q

        lift_pose = PoseStamped()
        lift_pose.header.frame_id = self._motion_frame
        lift_pose.pose.position.x = point[0]
        lift_pose.pose.position.y = point[1]
        lift_pose.pose.position.z = point[2] + self.grasp_offset_z + self.lift_distance_z
        lift_pose.pose.orientation = q

        place_hover_pose = PoseStamped()
        place_hover_pose.header.frame_id = self._motion_frame
        place_hover_pose.pose.position.x = point[0] + self.place_translation[0]
        place_hover_pose.pose.position.y = point[1] + self.place_translation[1]
        place_hover_pose.pose.position.z = (
            point[2] + self.grasp_offset_z + self.lift_distance_z + self.place_translation[2]
        )
        place_hover_pose.pose.orientation = q

        self.get_logger().info(
            "Planned real-robot point-cloud pick-place with detected orientation"
        )
        return self.execute_pose_sequence(hover_pose, grasp_pose, lift_pose, place_hover_pose)

    def closest_symmetric_grasp_orientation(self, orientation):
        if not self.minimize_symmetric_grasp_rotation:
            return copy_quaternion_msg(orientation)

        tcp_pose = self._last_tcp_pose
        if tcp_pose is None:
            return copy_quaternion_msg(orientation)

        target = quaternion_msg_to_array(orientation)
        current = quaternion_msg_to_array(tcp_pose.pose.orientation)
        target_rotation = quaternion_to_matrix(target)
        equivalent_rotation = target_rotation @ np.diag([-1.0, -1.0, 1.0])
        equivalent = np.array(matrix_to_quaternion(equivalent_rotation), dtype=float)

        target_distance = quaternion_rotation_distance(current, target)
        equivalent_distance = quaternion_rotation_distance(current, equivalent)
        if equivalent_distance < target_distance:
            self.get_logger().info(
                "Using 180-degree symmetric grasp orientation to reduce TCP rotation: "
                f"{math.degrees(target_distance):.1f} -> "
                f"{math.degrees(equivalent_distance):.1f} deg"
            )
            return quaternion_array_to_msg(equivalent)

        self.get_logger().info(
            "Using detected grasp orientation; symmetric alternative would rotate more: "
            f"{math.degrees(target_distance):.1f} vs "
            f"{math.degrees(equivalent_distance):.1f} deg"
        )
        return copy_quaternion_msg(orientation)

    def execute_pose_sequence(self, hover_pose, grasp_pose, lift_pose, place_hover_pose):
        if not self.execute_motion:
            self.get_logger().warn(
                "execute_motion is false; dry-run plan logged without moving."
            )
            return False
        if not self._send_gripper_goal(self.gripper_open_position, max_effort=100.0):
            return False
        if not self._compute_and_execute_cartesian_path(hover_pose):
            self.get_logger().error("Failed to move to hover pose")
            return False
        if not self._compute_and_execute_cartesian_path(grasp_pose):
            self.get_logger().error("Failed to move to grasp pose")
            return False
        if not self._send_gripper_goal(self.gripper_closed_position, max_effort=50.0):
            return False
        if not self._compute_and_execute_cartesian_path(lift_pose):
            self.get_logger().error("Failed to move to lift pose")
            return False
        if not self._compute_and_execute_cartesian_path(place_hover_pose):
            self.get_logger().error("Failed to move to place pose")
            return False
        if not self._send_gripper_goal(self.gripper_open_position, max_effort=100.0):
            return False
        if not self.move_to_initial_pose():
            self.get_logger().error("Failed to return to initial pose after place")
            return False
        return True


def rpy_matrix(roll, pitch, yaw):
    cr = math.cos(roll)
    sr = math.sin(roll)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    cy = math.cos(yaw)
    sy = math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def matrix_to_quaternion(matrix):
    trace = float(np.trace(matrix))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        x = (matrix[2, 1] - matrix[1, 2]) / scale
        y = (matrix[0, 2] - matrix[2, 0]) / scale
        z = (matrix[1, 0] - matrix[0, 1]) / scale
        w = 0.25 * scale
    else:
        diagonal_index = int(np.argmax(np.diag(matrix)))
        if diagonal_index == 0:
            scale = math.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
            x = 0.25 * scale
            y = (matrix[0, 1] + matrix[1, 0]) / scale
            z = (matrix[0, 2] + matrix[2, 0]) / scale
            w = (matrix[2, 1] - matrix[1, 2]) / scale
        elif diagonal_index == 1:
            scale = math.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
            x = (matrix[0, 1] + matrix[1, 0]) / scale
            y = 0.25 * scale
            z = (matrix[1, 2] + matrix[2, 1]) / scale
            w = (matrix[0, 2] - matrix[2, 0]) / scale
        else:
            scale = math.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
            x = (matrix[0, 2] + matrix[2, 0]) / scale
            y = (matrix[1, 2] + matrix[2, 1]) / scale
            z = 0.25 * scale
            w = (matrix[1, 0] - matrix[0, 1]) / scale

    quaternion = np.array([x, y, z, w], dtype=float)
    norm = np.linalg.norm(quaternion)
    if norm < 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    quaternion /= norm
    return tuple(float(value) for value in quaternion)


def quaternion_msg_to_array(quaternion):
    values = np.array(
        [quaternion.x, quaternion.y, quaternion.z, quaternion.w],
        dtype=float,
    )
    norm = np.linalg.norm(values)
    if norm < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
    return values / norm


def quaternion_array_to_msg(values):
    values = np.asarray(values, dtype=float)
    norm = np.linalg.norm(values)
    if norm < 1e-12:
        values = np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
    else:
        values = values / norm

    msg = Quaternion()
    msg.x = float(values[0])
    msg.y = float(values[1])
    msg.z = float(values[2])
    msg.w = float(values[3])
    return msg


def copy_quaternion_msg(quaternion):
    return quaternion_array_to_msg(quaternion_msg_to_array(quaternion))


def quaternion_rotation_distance(first, second):
    first = np.asarray(first, dtype=float)
    second = np.asarray(second, dtype=float)
    first /= max(np.linalg.norm(first), 1e-12)
    second /= max(np.linalg.norm(second), 1e-12)
    dot = float(abs(np.dot(first, second)))
    dot = max(-1.0, min(1.0, dot))
    return 2.0 * math.acos(dot)


def normalize_gripper_closing_axis(value):
    if isinstance(value, bool):
        return "+y" if value else "-y"

    axis = str(value).strip().lower()
    if axis == "y":
        axis = "+y"
    if axis in ("x", "+x", "+y", "-x", "-y"):
        return axis
    return "+y"


def delete_all_marker(frame_id, stamp):
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp
    marker.action = Marker.DELETEALL
    return marker


def sphere_marker(frame_id, stamp, marker_id, namespace, xyz, diameter, color):
    marker = base_marker(frame_id, stamp, marker_id, namespace, Marker.SPHERE, color)
    marker.pose.position.x = float(xyz[0])
    marker.pose.position.y = float(xyz[1])
    marker.pose.position.z = float(xyz[2])
    marker.pose.orientation.w = 1.0
    marker.scale.x = float(diameter)
    marker.scale.y = float(diameter)
    marker.scale.z = float(diameter)
    return marker


def line_marker(frame_id, stamp, marker_id, namespace, points, width, color):
    marker = base_marker(frame_id, stamp, marker_id, namespace, Marker.LINE_STRIP, color)
    marker.pose.orientation.w = 1.0
    marker.scale.x = float(width)
    marker.points = [ros_point(point) for point in points]
    return marker


def text_marker(frame_id, stamp, marker_id, namespace, xyz, text):
    marker = base_marker(
        frame_id,
        stamp,
        marker_id,
        namespace,
        Marker.TEXT_VIEW_FACING,
        (1.0, 1.0, 1.0, 1.0),
    )
    marker.pose.position.x = float(xyz[0])
    marker.pose.position.y = float(xyz[1])
    marker.pose.position.z = float(xyz[2])
    marker.pose.orientation.w = 1.0
    marker.scale.z = 0.04
    marker.text = text
    return marker


def base_marker(frame_id, stamp, marker_id, namespace, marker_type, color):
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp
    marker.ns = namespace
    marker.id = int(marker_id)
    marker.type = marker_type
    marker.action = Marker.ADD
    marker.color.r = float(color[0])
    marker.color.g = float(color[1])
    marker.color.b = float(color[2])
    marker.color.a = float(color[3])
    return marker


def ros_point(xyz):
    point = Point()
    point.x = float(xyz[0])
    point.y = float(xyz[1])
    point.z = float(xyz[2])
    return point


def draw_grasp_overlay(image, candidate):
    top_pixels = candidate.get("top_pixels")
    if top_pixels is None or top_pixels.shape[0] < 3:
        return

    pixels = top_pixels.astype(np.float32)
    rect = cv2.minAreaRect(pixels)
    box = cv2.boxPoints(rect)
    box = np.round(box).astype(np.int32)
    cv2.polylines(image, [box], isClosed=True, color=(0, 255, 255), thickness=2)

    center = tuple(np.round(rect[0]).astype(np.int32))
    cv2.circle(image, center, 5, (0, 120, 255), -1)

    finger_pixels = candidate.get("finger_pixels")
    if finger_pixels is None or finger_pixels.shape[0] < 2:
        return

    fingers = np.round(finger_pixels[:2]).astype(np.int32)
    start = tuple(fingers[0])
    end = tuple(fingers[1])
    cv2.line(image, start, end, (255, 0, 255), 2)
    cv2.circle(image, start, 7, (255, 0, 255), -1)
    cv2.circle(image, end, 7, (255, 0, 255), -1)
    cv2.circle(image, start, 11, (255, 255, 255), 2)
    cv2.circle(image, end, 11, (255, 255, 255), 2)


def draw_pixel_points(image, pixels, color, width, height, radius=1):
    if pixels.shape[0] == 0:
        return

    rounded = np.round(pixels).astype(np.int32)
    valid = (
        (rounded[:, 0] >= 0)
        & (rounded[:, 0] < width)
        & (rounded[:, 1] >= 0)
        & (rounded[:, 1] < height)
    )
    for x, y in rounded[valid]:
        cv2.circle(image, (int(x), int(y)), radius, color, -1)


def draw_status_box(image, lines):
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = 0.45
    thickness = 1
    padding = 8
    line_height = 18
    width = 0
    for line in lines:
        size, _ = cv2.getTextSize(line, font, scale, thickness)
        width = max(width, size[0])

    box_width = width + 2 * padding
    box_height = line_height * len(lines) + 2 * padding
    overlay = image.copy()
    cv2.rectangle(overlay, (8, 8), (8 + box_width, 8 + box_height), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.55, image, 0.45, 0.0, image)

    y = 8 + padding + 12
    for line in lines:
        cv2.putText(
            image,
            line,
            (8 + padding, y),
            font,
            scale,
            (255, 255, 255),
            thickness,
            cv2.LINE_AA,
        )
        y += line_height


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor()
    try:
        node = RealPointCloudPickPlace()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.close_gripper_backend()
            cv2.destroyAllWindows()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
