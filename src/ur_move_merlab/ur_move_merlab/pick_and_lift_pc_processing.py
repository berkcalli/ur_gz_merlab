import math
import time
from collections import defaultdict
from collections import deque

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from common_interfaces_merlab.srv import SendJointTrajectoryPoint
from geometry_msgs.msg import Pose
from geometry_msgs.msg import PoseStamped
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image
from sensor_msgs.msg import JointState
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float64MultiArray
from tf2_ros import TransformException

from ur_move_merlab.pick_and_lift_simple_grasping import move_to_initial_configuration
from ur_move_merlab.pick_and_lift_test import SimpleTaskManager
from ur_move_merlab.pick_and_lift_test import normalize_quaternion
from ur_move_merlab.pick_and_lift_test import set_top_down_gripper_orientation
from ur_move_merlab.pick_and_lift_test import wait_for_success


class PointCloudProcessingTaskManager(SimpleTaskManager):
    def __init__(self):
        super().__init__()
        self.declare_parameter("point_cloud_topic", "/camera/points")
        self.declare_parameter("image_topic", "/camera/image")
        self.declare_parameter("cloud_timeout_sec", 30.0)
        self.declare_parameter("voxel_leaf_size", 0.006)
        self.declare_parameter("ransac_iterations", 180)
        self.declare_parameter("plane_distance_threshold", 0.012)
        self.declare_parameter("object_min_height", 0.025)
        self.declare_parameter("object_max_height", 0.35)
        self.declare_parameter("cluster_tolerance", 0.045)
        self.declare_parameter("min_cluster_points", 35)
        self.declare_parameter("max_cluster_points", 12000)
        self.declare_parameter("top_surface_thickness", 0.025)
        self.declare_parameter("min_top_surface_points", 20)
        self.declare_parameter("display_grasp", True)
        self.declare_parameter("display_grasp_wait_sec", 3.0)
        self.declare_parameter("display_window_name", "pc_processing_grasp")
        self.declare_parameter("use_detected_grasp_orientation", True)
        self.declare_parameter("pre_grasp_hover_offset_z", 0.15)
        self.declare_parameter("min_grasp_table_clearance", 0.05)
        self.declare_parameter("gripper_open_position", 0.0)
        self.declare_parameter("gripper_open_wait_sec", 1.5)
        self.declare_parameter("place_x", 0.45)
        self.declare_parameter("place_y", -0.38)
        self.declare_parameter("place_z", 0.85)
        self.declare_parameter("place_transfer_z", 1.05)
        self.declare_parameter("max_objects", 10)
        self.declare_parameter("table_min_x", 0.15)
        self.declare_parameter("table_max_x", 0.75)
        self.declare_parameter("table_min_y", -0.35)
        self.declare_parameter("table_max_y", 0.35)
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter("release_base_joint_delta_deg", 90.0)
        self.declare_parameter("release_joint_move_time_sec", 0.5)
        self.declare_parameter(
            "controller_joints",
            [
                "shoulder_pan_joint",
                "shoulder_lift_joint",
                "elbow_joint",
                "wrist_1_joint",
                "wrist_2_joint",
                "wrist_3_joint",
            ],
        )

        self.point_cloud_topic = self.get_parameter("point_cloud_topic").value
        self.image_topic = self.get_parameter("image_topic").value
        self.cloud_timeout_sec = self.get_parameter("cloud_timeout_sec").value
        self.voxel_leaf_size = self.get_parameter("voxel_leaf_size").value
        self.ransac_iterations = self.get_parameter("ransac_iterations").value
        self.plane_distance_threshold = self.get_parameter("plane_distance_threshold").value
        self.object_min_height = self.get_parameter("object_min_height").value
        self.object_max_height = self.get_parameter("object_max_height").value
        self.cluster_tolerance = self.get_parameter("cluster_tolerance").value
        self.min_cluster_points = self.get_parameter("min_cluster_points").value
        self.max_cluster_points = self.get_parameter("max_cluster_points").value
        self.top_surface_thickness = self.get_parameter("top_surface_thickness").value
        self.min_top_surface_points = self.get_parameter("min_top_surface_points").value
        self.display_grasp = self.get_parameter("display_grasp").value
        self.display_grasp_wait_sec = self.get_parameter("display_grasp_wait_sec").value
        self.display_window_name = self.get_parameter("display_window_name").value
        self.use_detected_grasp_orientation = self.get_parameter(
            "use_detected_grasp_orientation"
        ).value
        self.pre_grasp_hover_offset_z = self.get_parameter(
            "pre_grasp_hover_offset_z"
        ).value
        self.min_grasp_table_clearance = self.get_parameter(
            "min_grasp_table_clearance"
        ).value
        self.gripper_open_position = self.get_parameter("gripper_open_position").value
        self.gripper_open_wait_sec = self.get_parameter("gripper_open_wait_sec").value
        self.place_x = self.get_parameter("place_x").value
        self.place_y = self.get_parameter("place_y").value
        self.place_z = self.get_parameter("place_z").value
        self.place_transfer_z = self.get_parameter("place_transfer_z").value
        self.max_objects = self.get_parameter("max_objects").value
        self.table_min_x = self.get_parameter("table_min_x").value
        self.table_max_x = self.get_parameter("table_max_x").value
        self.table_min_y = self.get_parameter("table_min_y").value
        self.table_max_y = self.get_parameter("table_max_y").value
        self.joint_state_topic = self.get_parameter("joint_state_topic").value
        self.release_base_joint_delta = math.radians(
            self.get_parameter("release_base_joint_delta_deg").value
        )
        self.release_joint_move_time_sec = float(
            self.get_parameter("release_joint_move_time_sec").value
        )
        self.controller_joints = list(self.get_parameter("controller_joints").value)
        self.latest_cloud = None
        self.latest_image = None
        self.latest_joint_state = None
        self.selected_grasp_table_z = None
        self.selected_grasp_height = None
        self.unsupported_image_encodings = set()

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
        )
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile,
        )
        self.joint_state_sub = self.create_subscription(
            JointState,
            self.joint_state_topic,
            self.joint_state_callback,
            10,
        )

        self.get_logger().info(f"Waiting for point clouds on {self.point_cloud_topic}")
        self.get_logger().info(f"Displaying detected grasps on {self.image_topic}")
        self.get_logger().info(f"Reading robot joints from {self.joint_state_topic}")
        self.cli_move_single_pose = self.create_client(
            SendJointTrajectoryPoint,
            "move_traj_single_point",
        )
        while not self.cli_move_single_pose.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("service not available, waiting again...")


    def point_cloud_callback(self, msg):
        self.latest_cloud = msg

    def clear_latest_cloud(self):
        self.latest_cloud = None

    def image_callback(self, msg):
        image = image_msg_to_bgr(msg, self.unsupported_image_encodings)
        if image is not None:
            self.latest_image = image

    def joint_state_callback(self, msg):
        if msg.name:
            self.latest_joint_state = msg

    def sendTrajSinglePointJoint(self, joint_refs, time_from_start=4):
        duration_sec = max(0.0, float(time_from_start))
        whole_sec = int(duration_sec)
        nanosec = int(round((duration_sec - whole_sec) * 1_000_000_000))
        if nanosec >= 1_000_000_000:
            whole_sec += 1
            nanosec -= 1_000_000_000

        self.req_traj_point.goal_point.positions = joint_refs
        self.req_traj_point.goal_point.time_from_start = Duration(
            sec=whole_sec,
            nanosec=nanosec,
        )
        return self.cli_move_single_pose.call_async(self.req_traj_point)

    def wait_for_joint_positions(self, timeout_sec=3.0):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok():
            joint_positions = self.current_joint_positions()
            if joint_positions is not None:
                return joint_positions
            if time.monotonic() >= deadline:
                missing = ", ".join(self.controller_joints)
                self.get_logger().error(
                    f"No complete joint state received for controller joints: {missing}"
                )
                return None
            rclpy.spin_once(self, timeout_sec=0.1)

    def current_joint_positions(self):
        if self.latest_joint_state is None:
            return None

        positions_by_name = dict(
            zip(self.latest_joint_state.name, self.latest_joint_state.position)
        )
        try:
            return [positions_by_name[joint] for joint in self.controller_joints]
        except KeyError:
            return None

    def wait_for_joint_target(self, target_positions, timeout_sec=3.0, tolerance=0.03):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok():
            joint_positions = self.current_joint_positions()
            if joint_positions is not None:
                max_error = max(
                    abs(actual - target)
                    for actual, target in zip(joint_positions, target_positions)
                )
                if max_error <= tolerance:
                    return True
            if time.monotonic() >= deadline:
                self.get_logger().error(
                    "Release joint target was not reached within tolerance "
                    f"{tolerance:.3f} rad"
                )
                return False
            rclpy.spin_once(self, timeout_sec=0.1)

    def move_to_release_configuration(self):
        joint_positions = self.wait_for_joint_positions()
        if joint_positions is None:
            return False

        release_positions = list(joint_positions)
        release_positions[0] += self.release_base_joint_delta
        self.get_logger().info(
            "Moving to release configuration: "
            f"{self.controller_joints[0]} "
            f"{joint_positions[0]:.3f} -> {release_positions[0]:.3f} rad"
        )

        future = self.sendTrajSinglePointJoint(
            release_positions,
            time_from_start=self.release_joint_move_time_sec,
        )
        if not wait_for_success(self, future, "Release joint trajectory request"):
            self.get_logger().warn(
                "Release trajectory service failed; checking measured joint state before aborting"
            )

        return self.wait_for_joint_target(
            release_positions,
            timeout_sec=max(5.0, self.release_joint_move_time_sec + 3.0),
        )

    def wait_for_cloud(self):
        deadline = time.monotonic() + self.cloud_timeout_sec
        while rclpy.ok() and self.latest_cloud is None:
            if time.monotonic() >= deadline:
                self.get_logger().error(
                    f"No point cloud received on {self.point_cloud_topic}"
                )
                return None
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.latest_cloud

    def find_grasp_candidates(self):
        cloud = self.wait_for_cloud()
        if cloud is None:
            return []

        points, pixels = point_cloud_to_xyz_uv_array(cloud)
        if points.shape[0] < self.min_cluster_points:
            self.get_logger().error(f"Point cloud has too few finite points: {points.shape[0]}")
            return []

        points = self.transform_points(points, cloud.header.frame_id)
        if points is None:
            return []

        points, pixels = voxel_downsample(points, self.voxel_leaf_size, pixels)
        plane = fit_major_plane(
            points,
            self.ransac_iterations,
            self.plane_distance_threshold,
        )
        if plane is None:
            self.get_logger().error("Could not identify a dominant plane")
            return []

        normal, offset, inlier_count = plane
        if np.dot(normal, np.array([0.0, 0.0, 1.0])) < 0.0:
            normal = -normal
            offset = -offset

        signed_distances = points @ normal + offset
        object_mask = (
            (signed_distances > self.object_min_height)
            & (signed_distances < self.object_max_height)
        )
        table_mask = (
            (points[:, 0] >= self.table_min_x)
            & (points[:, 0] <= self.table_max_x)
            & (points[:, 1] >= self.table_min_y)
            & (points[:, 1] <= self.table_max_y)
        )
        object_mask = object_mask & table_mask
        object_points = points[object_mask]
        object_heights = signed_distances[object_mask]
        object_pixels = pixels[object_mask]
        if object_points.shape[0] < self.min_cluster_points:
            self.get_logger().error(
                "No object points found above the dominant plane "
                f"(plane inliers={inlier_count})"
            )
            return []

        clusters = cluster_points_xy(
            object_points,
            self.cluster_tolerance,
            self.min_cluster_points,
            self.max_cluster_points,
        )
        if not clusters:
            self.get_logger().error("No object clusters found on the dominant plane")
            return []

        grasp_candidates = []
        for cluster_indices in clusters:
            cluster = object_points[cluster_indices]
            heights = object_heights[cluster_indices]
            cluster_pixels = object_pixels[cluster_indices]
            candidate = make_grasp_from_cluster(
                cluster,
                heights,
                cluster_pixels,
                normal,
                offset,
                self.top_surface_thickness,
                self.min_top_surface_points,
                self.target_frame,
            )
            if candidate is not None:
                grasp_candidates.append(candidate)

        if not grasp_candidates:
            self.get_logger().error("No cluster had enough top-surface points for PCA")
            return []

        grasp_candidates.sort(key=lambda candidate: candidate["score"], reverse=True)
        self.get_logger().info(
            f"Detected {len(grasp_candidates)} graspable object candidates "
            f"from {len(clusters)} clusters"
        )
        return grasp_candidates

    def find_best_grasp_pose(self):
        grasp_candidates = self.find_grasp_candidates()
        if not grasp_candidates:
            return None

        best = grasp_candidates[0]
        self.selected_grasp_table_z = best["table_z"]
        self.selected_grasp_height = best["height_above_table"]
        self.get_logger().info(
            "Selected PC grasp: "
            f"top_points={best['top_point_count']}, "
            f"center=({best['pose'].pose.position.x:.3f}, "
            f"{best['pose'].pose.position.y:.3f}, "
            f"{best['pose'].pose.position.z:.3f}), "
            f"height={best['height_above_table']:.3f}, "
            f"grasp_axis=({best['grasp_axis'][0]:.3f}, "
            f"{best['grasp_axis'][1]:.3f}, {best['grasp_axis'][2]:.3f})"
        )
        self.display_detected_grasp(best)
        return best["pose"]

    def openGripper(self):
        msg = self.make_gripper_command(self.gripper_open_position)
        self.gripper_command_pub.publish(msg)
        self.get_logger().info(
            f"Opening gripper: robotiq_finger_joint={self.gripper_open_position:.3f}"
        )

    def make_gripper_command(self, position):
        msg = Float64MultiArray()
        msg.data = [position]
        return msg

    def display_detected_grasp(self, candidate):
        if not self.display_grasp:
            return

        if self.latest_image is None:
            self.get_logger().warn(
                "No camera image received yet; cannot draw detected grasp rectangle"
            )
            return

        image = self.latest_image.copy()
        top_pixels = candidate.get("top_pixels")
        if top_pixels is not None and top_pixels.shape[0] >= 3:
            draw_grasp_rectangle(image, top_pixels)
        else:
            self.get_logger().warn("No image pixels available for detected top surface")

        try:
            cv2.imshow(self.display_window_name, image)
            deadline = time.monotonic() + self.display_grasp_wait_sec
            while rclpy.ok() and time.monotonic() < deadline:
                cv2.waitKey(30)
                rclpy.spin_once(self, timeout_sec=0.0)
        except cv2.error as exc:
            self.get_logger().warn(f"Could not display OpenCV grasp window: {exc}")

    def transform_points(self, points, source_frame):
        if not source_frame or source_frame == self.target_frame:
            return points

        end_time = time.monotonic() + 5.0
        while rclpy.ok() and time.monotonic() < end_time:
            if self.tf_buffer.can_transform(self.target_frame, source_frame, Time()):
                try:
                    transform = self.tf_buffer.lookup_transform(
                        self.target_frame,
                        source_frame,
                        Time(),
                    )
                except TransformException as exc:
                    self.get_logger().error(f"Point cloud TF lookup failed: {exc}")
                    return None

                return apply_transform_to_points(points, transform)
            rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().error(
            f"Could not transform point cloud from {source_frame} to {self.target_frame}"
        )
        self.get_logger().error(f"Known TF frames:\n{self.tf_buffer.all_frames_as_string()}")
        return None


def point_cloud_to_xyz_array(msg):
    points, _ = point_cloud_to_xyz_uv_array(msg)
    return points


def point_cloud_to_xyz_uv_array(msg):
    points = point_cloud2.read_points(
        msg,
        field_names=("x", "y", "z"),
        skip_nans=False,
    )
    if isinstance(points, np.ndarray):
        if points.dtype.names:
            xyz = np.column_stack(
                (
                    points["x"].reshape(-1),
                    points["y"].reshape(-1),
                    points["z"].reshape(-1),
                )
            )
        else:
            xyz = points.reshape((-1, points.shape[-1]))[:, :3]
        xyz = np.asarray(xyz, dtype=float).reshape((-1, 3))
        pixels = make_pixels_for_cloud(msg, xyz.shape[0])
    else:
        xyz_values = []
        pixel_values = []
        for index, point in enumerate(points):
            try:
                x, y, z = float(point["x"]), float(point["y"]), float(point["z"])
            except (IndexError, TypeError, ValueError):
                x, y, z = float(point[0]), float(point[1]), float(point[2])
            xyz_values.append((x, y, z))
            width = max(1, msg.width)
            pixel_values.append((index % width, index // width))
        xyz = np.array(xyz_values, dtype=float)
        pixels = np.array(pixel_values, dtype=np.float32)

    xyz = np.asarray(xyz, dtype=float)
    finite = np.isfinite(xyz).all(axis=1)
    return xyz[finite], pixels[finite]


def make_pixels_for_cloud(msg, point_count):
    if msg.width > 0 and msg.height > 0 and point_count == msg.width * msg.height:
        u, v = np.meshgrid(np.arange(msg.width), np.arange(msg.height))
        return np.column_stack((u.reshape(-1), v.reshape(-1))).astype(np.float32)

    u = np.arange(point_count) % max(1, msg.width)
    v = np.arange(point_count) // max(1, msg.width)
    return np.column_stack((u, v)).astype(np.float32)


def image_msg_to_bgr(msg, unsupported_encodings):
    image = np.frombuffer(msg.data, dtype=np.uint8)

    if msg.encoding in ("rgb8", "bgr8"):
        image = image.reshape((msg.height, msg.step))[:, : msg.width * 3]
        image = image.reshape((msg.height, msg.width, 3))
        if msg.encoding == "rgb8":
            return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        return image.copy()

    if msg.encoding in ("rgba8", "bgra8"):
        image = image.reshape((msg.height, msg.step))[:, : msg.width * 4]
        image = image.reshape((msg.height, msg.width, 4))
        if msg.encoding == "rgba8":
            return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
        return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)

    if msg.encoding == "mono8":
        image = image.reshape((msg.height, msg.step))[:, : msg.width]
        return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)

    if msg.encoding not in unsupported_encodings:
        unsupported_encodings.add(msg.encoding)
    return None


def apply_transform_to_points(points, transform_stamped):
    transform = transform_stamped.transform
    rotation = quaternion_to_matrix(
        (
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z,
            transform.rotation.w,
        )
    )
    translation = np.array(
        [transform.translation.x, transform.translation.y, transform.translation.z]
    )
    return points @ rotation.T + translation


def voxel_downsample(points, leaf_size, pixels=None):
    if leaf_size <= 0.0 or points.shape[0] == 0:
        if pixels is not None:
            return points, pixels
        return points

    keys = np.floor(points / leaf_size).astype(np.int64)
    _, unique_indices = np.unique(keys, axis=0, return_index=True)
    unique_indices = np.sort(unique_indices)
    if pixels is not None:
        return points[unique_indices], pixels[unique_indices]
    return points[unique_indices]


def fit_major_plane(points, iterations, distance_threshold):
    if points.shape[0] < 3:
        return None

    rng = np.random.default_rng()
    best_normal = None
    best_offset = 0.0
    best_inlier_count = 0
    sample_count = points.shape[0]

    for _ in range(iterations):
        sample_indices = rng.choice(sample_count, size=3, replace=False)
        p0, p1, p2 = points[sample_indices]
        normal = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue

        normal = normal / norm
        offset = -float(np.dot(normal, p0))
        distances = np.abs(points @ normal + offset)
        inlier_count = int(np.count_nonzero(distances < distance_threshold))
        if inlier_count > best_inlier_count:
            best_normal = normal
            best_offset = offset
            best_inlier_count = inlier_count

    if best_normal is None:
        return None

    distances = np.abs(points @ best_normal + best_offset)
    inliers = points[distances < distance_threshold]
    if inliers.shape[0] >= 3:
        centroid = inliers.mean(axis=0)
        _, _, vh = np.linalg.svd(inliers - centroid, full_matrices=False)
        best_normal = vh[-1]
        best_offset = -float(np.dot(best_normal, centroid))
        best_inlier_count = inliers.shape[0]

    return best_normal, best_offset, best_inlier_count


def cluster_points_xy(points, tolerance, min_points, max_points):
    if points.shape[0] == 0:
        return []

    cell_size = max(tolerance, 1e-4)
    cells = defaultdict(list)
    cell_keys = np.floor(points[:, :2] / cell_size).astype(np.int64)
    for index, key in enumerate(cell_keys):
        cells[(int(key[0]), int(key[1]))].append(index)

    visited = np.zeros(points.shape[0], dtype=bool)
    clusters = []
    neighbor_radius = max(1, int(math.ceil(tolerance / cell_size)))

    for seed in range(points.shape[0]):
        if visited[seed]:
            continue

        cluster = []
        queue = deque([seed])
        visited[seed] = True

        while queue:
            current = queue.popleft()
            cluster.append(current)
            key_x, key_y = cell_keys[current]
            for dx in range(-neighbor_radius, neighbor_radius + 1):
                for dy in range(-neighbor_radius, neighbor_radius + 1):
                    for neighbor in cells.get((int(key_x + dx), int(key_y + dy)), []):
                        if visited[neighbor]:
                            continue
                        if np.linalg.norm(points[current, :2] - points[neighbor, :2]) > tolerance:
                            continue
                        visited[neighbor] = True
                        queue.append(neighbor)

        if min_points <= len(cluster) <= max_points:
            clusters.append(np.array(cluster, dtype=np.int64))

    clusters.sort(key=len, reverse=True)
    return clusters


def make_grasp_from_cluster(
    cluster,
    heights,
    pixels,
    plane_normal,
    plane_offset,
    top_surface_thickness,
    min_top_surface_points,
    target_frame,
    gripper_closing_axis="x",
):
    top_height = float(np.max(heights))
    top_mask = heights >= top_height - top_surface_thickness
    top_points = cluster[top_mask]
    top_pixels = pixels[top_mask]
    if top_points.shape[0] < min_top_surface_points:
        return None

    centroid = top_points.mean(axis=0)
    centered = top_points - centroid
    covariance = centered.T @ centered / max(1, top_points.shape[0] - 1)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    normal_axis_index = int(np.argmax(np.abs(eigenvectors.T @ plane_normal)))
    in_plane_indices = [
        index for index in range(eigenvectors.shape[1]) if index != normal_axis_index
    ]
    short_axis_index = min(in_plane_indices, key=lambda index: eigenvalues[index])
    long_axis_index = max(in_plane_indices, key=lambda index: eigenvalues[index])
    short_axis = project_onto_plane(eigenvectors[:, short_axis_index], plane_normal)
    long_axis = project_onto_plane(eigenvectors[:, long_axis_index], plane_normal)
    if short_axis is None or long_axis is None:
        return None
    grasp_axis = short_axis
    if grasp_axis is None:
        return None
    if grasp_axis[0] < 0.0:
        grasp_axis = -grasp_axis
    if long_axis[0] < 0.0:
        long_axis = -long_axis

    orientation = top_down_closing_axis_quaternion(
        grasp_axis,
        plane_normal,
        gripper_closing_axis,
    )

    pose = PoseStamped()
    pose.header.frame_id = target_frame
    pose.pose.position.x = float(centroid[0])
    pose.pose.position.y = float(centroid[1])
    pose.pose.position.z = float(centroid[2])
    pose.pose.orientation.x = orientation[0]
    pose.pose.orientation.y = orientation[1]
    pose.pose.orientation.z = orientation[2]
    pose.pose.orientation.w = orientation[3]

    table_z = table_z_at_xy(centroid[0], centroid[1], plane_normal, plane_offset)
    planar_extent = np.ptp(top_points @ grasp_axis)
    short_extent = float(np.ptp(top_points @ short_axis))
    long_extent = float(np.ptp(top_points @ long_axis))
    finger_points, finger_pixels = planned_finger_points(
        top_points,
        top_pixels,
        centroid,
        grasp_axis,
    )
    score = float(top_points.shape[0]) + 100.0 * float(planar_extent)
    return {
        "pose": pose,
        "grasp_axis": grasp_axis,
        "long_axis": long_axis,
        "short_axis": short_axis,
        "short_extent": short_extent,
        "long_extent": long_extent,
        "gripper_closing_axis": gripper_closing_axis,
        "score": score,
        "top_point_count": top_points.shape[0],
        "top_pixels": top_pixels,
        "finger_points": finger_points,
        "finger_pixels": finger_pixels,
        "table_z": table_z,
        "height_above_table": top_height,
    }


def planned_finger_points(top_points, top_pixels, centroid, grasp_axis):
    if top_points.shape[0] < 2 or top_pixels.shape[0] < 2:
        return None, None

    centered = top_points - centroid
    projections = centered @ grasp_axis
    low, high = np.percentile(projections, [5.0, 95.0])
    if high <= low:
        low = float(np.min(projections))
        high = float(np.max(projections))

    finger_points = np.array(
        [
            centroid + low * grasp_axis,
            centroid + high * grasp_axis,
        ],
        dtype=np.float32,
    )

    pixel_axis = pca_pixel_axis(top_pixels)
    if pixel_axis is None:
        low_index = int(np.argmin(projections))
        high_index = int(np.argmax(projections))
        return finger_points, np.array(
            [top_pixels[low_index], top_pixels[high_index]],
            dtype=np.float32,
        )

    pixel_center = np.mean(top_pixels, axis=0)
    pixel_projections = (top_pixels - pixel_center) @ pixel_axis
    pixel_low, pixel_high = np.percentile(pixel_projections, [5.0, 95.0])
    if pixel_high <= pixel_low:
        pixel_low = float(np.min(pixel_projections))
        pixel_high = float(np.max(pixel_projections))

    finger_pixels = np.array(
        [
            pixel_center + pixel_low * pixel_axis,
            pixel_center + pixel_high * pixel_axis,
        ],
        dtype=np.float32,
    )
    return finger_points, finger_pixels


def pca_pixel_axis(pixels):
    if pixels.shape[0] < 2:
        return None

    centered = pixels.astype(np.float32) - np.mean(pixels, axis=0)
    covariance = centered.T @ centered / max(1, pixels.shape[0] - 1)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    axis = eigenvectors[:, int(np.argmin(eigenvalues))]
    norm = np.linalg.norm(axis)
    if norm < 1e-9:
        return None
    return axis / norm


def draw_grasp_rectangle(image, top_pixels):
    pixels = top_pixels.astype(np.float32)
    rect = cv2.minAreaRect(pixels)
    box = cv2.boxPoints(rect)
    box = np.round(box).astype(np.int32)

    cv2.polylines(image, [box], isClosed=True, color=(0, 255, 255), thickness=2)
    center = tuple(np.round(rect[0]).astype(np.int32))
    cv2.circle(image, center, 5, (0, 120, 255), -1)

    width, height = rect[1]
    angle = math.radians(rect[2])
    if height > width:
        angle += math.pi / 2.0
        length = height
    else:
        length = width

    direction = np.array([math.cos(angle), math.sin(angle)])
    half = max(20.0, 0.5 * float(length))
    start = np.round(np.array(center) - half * direction).astype(np.int32)
    end = np.round(np.array(center) + half * direction).astype(np.int32)
    cv2.arrowedLine(
        image,
        tuple(start),
        tuple(end),
        (0, 0, 255),
        2,
        tipLength=0.18,
    )


def execute_grasp_place_and_release(task_manager, grasp_pose):
    target_pose = copy_pose(grasp_pose.pose)
    target_pose.position.z += task_manager.grasp_approach_offset_z
    if task_manager.selected_grasp_table_z is not None:
        min_tcp_z = (
            task_manager.selected_grasp_table_z
            + task_manager.min_grasp_table_clearance
            + task_manager.grasp_approach_offset_z
        )
        if target_pose.position.z < min_tcp_z:
            original_z = target_pose.position.z
            target_pose.position.z = min_tcp_z
            task_manager.get_logger().warn(
                "Clamped grasp height to preserve table clearance: "
                f"object_height={task_manager.selected_grasp_height:.3f}, "
                f"table_z={task_manager.selected_grasp_table_z:.3f}, "
                f"tcp_to_grasp_z={task_manager.grasp_approach_offset_z:.3f}, "
                f"original_z={original_z:.3f}, target_z={target_pose.position.z:.3f}"
            )
    if not task_manager.use_detected_grasp_orientation:
        set_top_down_gripper_orientation(target_pose)

    hover_pose = copy_pose(target_pose)
    hover_pose.position.z += task_manager.pre_grasp_hover_offset_z
    task_manager.get_logger().info(
        f"Moving above grasp pose in {task_manager.target_frame}: "
        f"x={hover_pose.position.x:.3f}, "
        f"y={hover_pose.position.y:.3f}, "
        f"z={hover_pose.position.z:.3f}"
    )
    if not send_cartesian_pose_step(
        task_manager,
        hover_pose,
        "Pre-grasp hover pose request",
    ):
        return False

    task_manager.get_logger().info(
        f"Descending vertically to grasp pose in {task_manager.target_frame}: "
        f"x={target_pose.position.x:.3f}, "
        f"y={target_pose.position.y:.3f}, "
        f"z={target_pose.position.z:.3f}"
    )
    if not send_cartesian_pose_step(
        task_manager,
        target_pose,
        "Cartesian grasp pose request",
    ):
        return False

    task_manager.closeGripper()
    wait_with_spin(task_manager, task_manager.gripper_close_wait_sec)

    lift_pose = copy_pose(target_pose)
    lift_pose.position.z += task_manager.lift_height
    task_manager.get_logger().info(
        f"Lifting object to z={lift_pose.position.z:.3f}"
    )
    future = task_manager.sendPose(lift_pose)
    if not wait_for_success(task_manager, future, "Lift pose request"):
        return False

    release_completed = task_manager.move_to_release_configuration()
    if not release_completed:
        task_manager.get_logger().warn(
            "Release joint move did not complete cleanly; opening gripper anyway"
        )

    task_manager.openGripper()
    wait_with_spin(task_manager, task_manager.gripper_open_wait_sec)
    return release_completed


def send_cartesian_pose_step(task_manager, pose, label):
    future = task_manager.sendPose(pose)
    return wait_for_success(task_manager, future, label)


def copy_pose(source):
    pose = Pose()
    pose.position.x = source.position.x
    pose.position.y = source.position.y
    pose.position.z = source.position.z
    pose.orientation.x = source.orientation.x
    pose.orientation.y = source.orientation.y
    pose.orientation.z = source.orientation.z
    pose.orientation.w = source.orientation.w
    return pose


def wait_with_spin(node, wait_sec):
    end_time = time.monotonic() + wait_sec
    while rclpy.ok() and time.monotonic() < end_time:
        rclpy.spin_once(node, timeout_sec=0.1)


def pick_place_all_objects(task_manager):
    completed = 0
    task_manager.openGripper()
    wait_with_spin(task_manager, task_manager.gripper_open_wait_sec)

    while rclpy.ok() and completed < task_manager.max_objects:
        task_manager.clear_latest_cloud()
        grasp_pose = task_manager.find_best_grasp_pose()
        if grasp_pose is None:
            task_manager.get_logger().info(
                f"No remaining grasp candidates on the table; completed {completed} objects"
            )
            return completed

        if not execute_grasp_place_and_release(task_manager, grasp_pose):
            task_manager.get_logger().error("Pick-place cycle failed")
            return completed

        completed += 1
        task_manager.get_logger().info(
            f"Completed pick-place cycle {completed}; returning to initial configuration"
        )
        if not move_to_initial_configuration(task_manager):
            task_manager.get_logger().error("Failed to return to initial configuration")
            return completed

    if completed >= task_manager.max_objects:
        task_manager.get_logger().warn(
            f"Reached max_objects={task_manager.max_objects}; stopping pick-place loop"
        )
    return completed


def project_onto_plane(vector, normal):
    projected = vector - np.dot(vector, normal) * normal
    norm = np.linalg.norm(projected)
    if norm < 1e-9:
        return None
    return projected / norm


def table_z_at_xy(x, y, normal, offset):
    if abs(normal[2]) < 1e-9:
        return None
    return float(-(normal[0] * x + normal[1] * y + offset) / normal[2])


def top_down_axis_quaternion(major_axis, plane_normal):
    return top_down_closing_axis_quaternion(major_axis, plane_normal, "x")


def top_down_closing_axis_quaternion(closing_axis, plane_normal, gripper_closing_axis):
    closing_axis = closing_axis / np.linalg.norm(closing_axis)
    z_axis = -plane_normal / np.linalg.norm(plane_normal)
    gripper_closing_axis = str(gripper_closing_axis).lower()

    if gripper_closing_axis in ("y", "+y"):
        y_axis = closing_axis
        x_axis = np.cross(y_axis, z_axis)
        x_axis = x_axis / np.linalg.norm(x_axis)
        y_axis = np.cross(z_axis, x_axis)
    elif gripper_closing_axis == "-y":
        y_axis = -closing_axis
        x_axis = np.cross(y_axis, z_axis)
        x_axis = x_axis / np.linalg.norm(x_axis)
        y_axis = np.cross(z_axis, x_axis)
    elif gripper_closing_axis == "-x":
        x_axis = -closing_axis
        y_axis = np.cross(z_axis, x_axis)
        y_axis = y_axis / np.linalg.norm(y_axis)
        x_axis = np.cross(y_axis, z_axis)
    else:
        x_axis = closing_axis
        y_axis = np.cross(z_axis, x_axis)
        y_axis = y_axis / np.linalg.norm(y_axis)
        x_axis = np.cross(y_axis, z_axis)

    rotation = np.column_stack((x_axis, y_axis, z_axis))
    return quaternion_from_matrix(rotation)


def quaternion_to_matrix(quaternion):
    qx, qy, qz, qw = normalize_quaternion(quaternion)
    return np.array(
        [
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
            [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
            [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ]
    )


def quaternion_from_matrix(matrix):
    trace = float(np.trace(matrix))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * scale
        qx = (matrix[2, 1] - matrix[1, 2]) / scale
        qy = (matrix[0, 2] - matrix[2, 0]) / scale
        qz = (matrix[1, 0] - matrix[0, 1]) / scale
    elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
        qw = (matrix[2, 1] - matrix[1, 2]) / scale
        qx = 0.25 * scale
        qy = (matrix[0, 1] + matrix[1, 0]) / scale
        qz = (matrix[0, 2] + matrix[2, 0]) / scale
    elif matrix[1, 1] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
        qw = (matrix[0, 2] - matrix[2, 0]) / scale
        qx = (matrix[0, 1] + matrix[1, 0]) / scale
        qy = 0.25 * scale
        qz = (matrix[1, 2] + matrix[2, 1]) / scale
    else:
        scale = math.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
        qw = (matrix[1, 0] - matrix[0, 1]) / scale
        qx = (matrix[0, 2] + matrix[2, 0]) / scale
        qy = (matrix[1, 2] + matrix[2, 1]) / scale
        qz = 0.25 * scale

    return normalize_quaternion((qx, qy, qz, qw))


def main(args=None):
    rclpy.init(args=args)
    task_manager = PointCloudProcessingTaskManager()

    if move_to_initial_configuration(task_manager):
        pick_place_all_objects(task_manager)

    cv2.destroyAllWindows()
    task_manager.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
