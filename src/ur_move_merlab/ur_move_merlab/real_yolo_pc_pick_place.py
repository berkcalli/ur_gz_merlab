import ast
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Quaternion
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

from ur_move_merlab.pick_and_lift_pc_processing import cluster_points_xy
from ur_move_merlab.pick_and_lift_pc_processing import fit_major_plane
from ur_move_merlab.pick_and_lift_pc_processing import make_grasp_from_cluster
from ur_move_merlab.pick_and_lift_pc_processing import planned_finger_points
from ur_move_merlab.pick_and_lift_pc_processing import point_cloud_to_xyz_uv_array
from ur_move_merlab.pick_and_lift_pc_processing import quaternion_to_matrix
from ur_move_merlab.pick_and_lift_pc_processing import table_z_at_xy
from ur_move_merlab.pick_and_lift_pc_processing import top_down_closing_axis_quaternion
from ur_move_merlab.pick_and_lift_pc_processing import voxel_downsample
from ur_move_merlab.real_click_pick_place import float_list_from_parameter
from ur_move_merlab.real_click_pick_place import quaternion_from_euler
from ur_move_merlab.real_pc_pick_place import RealPointCloudPickPlace
from ur_move_merlab.real_pc_pick_place import draw_grasp_overlay


DEFAULT_CLASS_NAMES = ["glass", "metal", "paper", "plastic"]
REAL_PC_PCA_CAMERA_OFFSET_XYZRPY = [
    0.08,
    -0.065,
    0.0,
    0.0,
    0.0,
    1.57079632679,
]
BBOX_CENTER_CAMERA_OFFSET_XYZRPY = [
    0.08,
    0.0,
    0.0,
    0.0,
    0.0,
    1.57079632679,
]


class RealYoloPointCloudPickPlace(RealPointCloudPickPlace):
    def __init__(self):
        super().__init__("real_yolo_pc_pick_place")
        self.declare_parameter("yolo_model_path", default_model_path())
        self.declare_parameter("yolo_imgsz", 640)
        self.declare_parameter("yolo_conf", 0.25)
        self.declare_parameter("yolo_iou", 0.45)
        self.declare_parameter("yolo_class_names", DEFAULT_CLASS_NAMES)
        self.declare_parameter("yolo_allowed_classes", DEFAULT_CLASS_NAMES)
        self.declare_parameter("yolo_roi_xywh", [15.0, 15.0, 610.0, 450.0])
        self.declare_parameter("yolo_box_padding_px", 4.0)
        self.declare_parameter("yolo_min_points_in_box", 35)
        self.declare_parameter("yolo_grasp_planner", "pca")
        self.declare_parameter("yolo_local_base_percentile", 5.0)
        self.declare_parameter("yolo_max_local_height", 0.50)
        self.declare_parameter("yolo_use_ransac_table_height", True)
        self.declare_parameter("yolo_prefer_high_confidence", True)
        self.declare_parameter("parallel_jaw_angle_samples", 18)
        self.declare_parameter("parallel_jaw_line_samples", 1)
        self.declare_parameter("parallel_jaw_min_width", 0.005)
        self.declare_parameter("parallel_jaw_max_width", 0.085)
        self.declare_parameter("parallel_jaw_contact_band", 0.012)
        self.declare_parameter("parallel_jaw_line_band", 0.030)
        self.declare_parameter("thin_object_grasp_enabled", True)
        self.declare_parameter("thin_object_height_threshold", 0.035)
        self.declare_parameter("thin_object_table_clearance", 0.005)
        self.declare_parameter("robot_speed_scaling", 0.1)
        self.declare_parameter("robot_acceleration_scaling", 0.2)
        self.declare_parameter("class_place_mode", "translation")
        self.declare_parameter("glass_place_translation", [0.25, -0.18, 0.0])
        self.declare_parameter("paper_place_translation", [0.25, -0.06, 0.0])
        self.declare_parameter("metal_place_translation", [0.25, 0.06, 0.0])
        self.declare_parameter("plastic_place_translation", [0.25, 0.18, 0.0])

        self.yolo_model_path = self.get_parameter("yolo_model_path").value
        self.yolo_imgsz = int(self.get_parameter("yolo_imgsz").value)
        self.yolo_conf = float(self.get_parameter("yolo_conf").value)
        self.yolo_iou = float(self.get_parameter("yolo_iou").value)
        self.yolo_class_names = string_list_from_parameter(
            self.get_parameter("yolo_class_names").value,
            "yolo_class_names",
        )
        self.yolo_allowed_classes = {
            item.lower()
            for item in string_list_from_parameter(
                self.get_parameter("yolo_allowed_classes").value,
                "yolo_allowed_classes",
            )
        }
        self.yolo_roi_xywh = roi_from_parameter(
            self.get_parameter("yolo_roi_xywh").value,
            "yolo_roi_xywh",
        )
        self.yolo_box_padding_px = float(
            self.get_parameter("yolo_box_padding_px").value
        )
        self.yolo_min_points_in_box = int(
            self.get_parameter("yolo_min_points_in_box").value
        )
        self.yolo_grasp_planner = normalize_grasp_planner(
            self.get_parameter("yolo_grasp_planner").value
        )
        self.yolo_local_base_percentile = float(
            self.get_parameter("yolo_local_base_percentile").value
        )
        self.yolo_max_local_height = float(
            self.get_parameter("yolo_max_local_height").value
        )
        self.yolo_use_ransac_table_height = self.get_parameter(
            "yolo_use_ransac_table_height"
        ).value
        self.yolo_prefer_high_confidence = self.get_parameter(
            "yolo_prefer_high_confidence"
        ).value
        self.parallel_jaw_angle_samples = max(
            4,
            int(self.get_parameter("parallel_jaw_angle_samples").value),
        )
        self.parallel_jaw_min_width = max(
            0.0,
            float(self.get_parameter("parallel_jaw_min_width").value),
        )
        self.parallel_jaw_max_width = max(
            self.parallel_jaw_min_width,
            float(self.get_parameter("parallel_jaw_max_width").value),
        )
        self.parallel_jaw_contact_band = max(
            0.001,
            float(self.get_parameter("parallel_jaw_contact_band").value),
        )
        self.parallel_jaw_line_band = max(
            0.001,
            float(self.get_parameter("parallel_jaw_line_band").value),
        )
        self.thin_object_grasp_enabled = self.get_parameter(
            "thin_object_grasp_enabled"
        ).value
        self.thin_object_height_threshold = float(
            self.get_parameter("thin_object_height_threshold").value
        )
        self.thin_object_table_clearance = float(
            self.get_parameter("thin_object_table_clearance").value
        )
        self.move_vel = clamp_scaling_factor(
            self.get_parameter("robot_speed_scaling").value,
            "robot_speed_scaling",
        )
        self.move_acc = clamp_scaling_factor(
            self.get_parameter("robot_acceleration_scaling").value,
            "robot_acceleration_scaling",
        )
        self.class_place_mode = normalize_place_mode(
            self.get_parameter("class_place_mode").value
        )
        self.class_place_targets = {
            "glass": float_list_from_parameter(
                self.get_parameter("glass_place_translation").value,
                "glass_place_translation",
            ),
            "paper": float_list_from_parameter(
                self.get_parameter("paper_place_translation").value,
                "paper_place_translation",
            ),
            "metal": float_list_from_parameter(
                self.get_parameter("metal_place_translation").value,
                "metal_place_translation",
            ),
            "plastic": float_list_from_parameter(
                self.get_parameter("plastic_place_translation").value,
                "plastic_place_translation",
            ),
        }
        self.yolo_model = self.load_yolo_model(self.yolo_model_path)
        self.get_logger().info(
            "YOLO point-cloud pick-place ready: "
            f"model={self.yolo_model_path}, "
            f"classes={sorted(self.yolo_allowed_classes)}, "
            f"roi_xywh={self.yolo_roi_xywh}, "
            f"grasp_planner={self.yolo_grasp_planner}, "
            f"class_place_mode={self.class_place_mode}, "
            f"speed_scaling={self.move_vel:.3f}, "
            f"acceleration_scaling={self.move_acc:.3f}"
        )

    def load_yolo_model(self, model_path):
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise RuntimeError(
                "The ultralytics package is required for real_yolo_pc_pick_place. "
                "Install it in the ROS Python environment or use a model publisher node."
            ) from exc

        path = Path(str(model_path)).expanduser()
        if not path.is_absolute():
            path = Path.cwd() / path
        if not path.exists():
            raise FileNotFoundError(f"YOLO model file does not exist: {path}")
        return YOLO(str(path))

    def wait_for_image(self):
        deadline = time.monotonic() + self.cloud_timeout_sec
        while rclpy.ok() and self.latest_image is None:
            if time.monotonic() >= deadline:
                self.get_logger().error(f"No image received on {self.image_topic}")
                return None
            time.sleep(0.05)
        return self.latest_image

    def find_best_grasp_candidate(self):
        image = self.wait_for_image()
        if image is None:
            return None
        detections = self.detect_objects(image)
        if not detections:
            self.get_logger().warn("YOLO found no allowed recyclable objects")
            return None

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

        table_plane = self.fit_table_plane_for_height(points)

        grasp_candidates = []
        for detection in detections:
            cloud_detection = self.detection_in_cloud_uv_frame(
                detection,
                image,
                cloud,
            )
            box_mask = pixels_in_box(
                pixels,
                cloud_detection["xyxy"],
                self.yolo_box_padding_px,
            )
            box_point_count = int(np.count_nonzero(box_mask))
            if box_point_count == 0:
                self.get_logger().warn(
                    "Skipping YOLO detection with no point-cloud support: "
                    f"class={detection['class_name']}, "
                    f"points={box_point_count}"
                )
                continue
            if (
                box_point_count < self.yolo_min_points_in_box
                and self.yolo_grasp_planner != "bbox_center_oriented"
            ):
                self.get_logger().warn(
                    "YOLO detection has sparse point-cloud support; "
                    "trying bbox-center fallback if needed: "
                    f"class={detection['class_name']}, "
                    f"points={box_point_count}"
                )

            grasp_candidates.extend(
                self.make_detection_grasp_candidates(
                    points[box_mask],
                    pixels[box_mask],
                    cloud_detection,
                    table_plane,
                )
            )

        if not grasp_candidates:
            self.get_logger().error(
                "No YOLO detection had enough point-cloud support for a grasp"
            )
            self.display_yolo_overlay(image, detections, None)
            return None

        grasp_candidates.sort(key=self.candidate_sort_key, reverse=True)
        best = grasp_candidates[0]
        pose = best["pose"].pose.position
        self.get_logger().info(
            "Selected YOLO point-cloud grasp: "
            f"planner={best.get('planner', 'pca')}, "
            f"class={best['class_name']}, "
            f"confidence={best['confidence']:.2f}, "
            f"candidates={len(grasp_candidates)}, "
            f"box_points={best['box_point_count']}, "
            f"object_support_points={best.get('object_support_point_count', best['box_point_count'])}, "
            f"top_points={best['top_point_count']}, "
            f"center=({pose.x:.3f}, {pose.y:.3f}, {pose.z:.3f}), "
            f"local_height={best['height_above_table']:.3f}, "
            f"short_extent={best['short_extent']:.3f}, "
            f"long_extent={best['long_extent']:.3f}"
        )
        self.publish_grasp_marker_array(best)
        self.display_detected_grasp(best)
        return best

    def detection_in_cloud_uv_frame(self, detection, image, cloud):
        cloud_detection = dict(detection)
        cloud_detection["image_xyxy"] = detection["xyxy"]
        cloud_detection["image_detection"] = detection

        image_height, image_width = image.shape[:2]
        cloud_width = int(getattr(cloud, "width", 0) or 0)
        cloud_height = int(getattr(cloud, "height", 0) or 0)
        if image_width <= 0 or image_height <= 0 or cloud_width <= 0 or cloud_height <= 0:
            return cloud_detection

        scale_x = float(cloud_width) / float(image_width)
        scale_y = float(cloud_height) / float(image_height)
        if abs(scale_x - 1.0) < 1e-6 and abs(scale_y - 1.0) < 1e-6:
            return cloud_detection

        xyxy = np.asarray(detection["xyxy"], dtype=float).copy()
        xyxy[[0, 2]] *= scale_x
        xyxy[[1, 3]] *= scale_y
        cloud_detection["xyxy"] = xyxy
        self.get_logger().warn(
            "Mapping YOLO box from RGB image pixels to point-cloud UV frame: "
            f"image={image_width}x{image_height}, "
            f"cloud={cloud_width}x{cloud_height}, "
            f"scale=({scale_x:.3f}, {scale_y:.3f})"
        )
        return cloud_detection

    def fit_table_plane_for_height(self, points):
        if not self.yolo_use_ransac_table_height:
            return None

        plane = fit_major_plane(
            points,
            self.ransac_iterations,
            self.plane_distance_threshold,
        )
        if plane is None:
            self.get_logger().warn(
                "Could not fit RANSAC table plane for thin-object height clamp; "
                "falling back to YOLO-box local base"
            )
            return None

        normal, offset, inlier_count = plane
        if np.dot(normal, np.array([0.0, 0.0, 1.0])) < 0.0:
            normal = -normal
            offset = -offset

        self.get_logger().info(
            "RANSAC table plane for thin-object clamp: "
            f"inliers={inlier_count}, "
            f"normal=({normal[0]:.3f}, {normal[1]:.3f}, {normal[2]:.3f}), "
            f"offset={offset:.3f}"
        )
        return normal, offset

    def make_detection_grasp_candidates(
        self,
        box_points,
        box_pixels,
        detection,
        table_plane,
    ):
        if box_points.shape[0] == 0:
            return []

        base_z = float(
            np.percentile(
                box_points[:, 2],
                np.clip(self.yolo_local_base_percentile, 0.0, 50.0),
            )
        )
        heights = box_points[:, 2] - base_z
        height_mask = (heights >= 0.0) & (heights <= self.yolo_max_local_height)
        box_points = box_points[height_mask]
        box_pixels = box_pixels[height_mask]
        heights = heights[height_mask]
        object_support_count = int(
            np.count_nonzero(heights >= self.object_min_height)
        )
        if box_points.shape[0] == 0:
            self.get_logger().warn(
                "Skipping YOLO detection after local Z cleanup: "
                f"class={detection['class_name']}, points={box_points.shape[0]}"
            )
            return []

        normal = np.array([0.0, 0.0, 1.0], dtype=float)
        offset = -base_z

        if self.yolo_grasp_planner == "bbox_center_oriented":
            candidate = self.make_bbox_center_oriented_grasp(
                box_points,
                heights,
                box_pixels,
                detection,
                normal,
                offset,
            )
            if candidate is None:
                return []
            self.apply_bbox_center_camera_offset(candidate)
            self.finalize_yolo_candidate(
                candidate,
                detection,
                int(box_points.shape[0]),
                object_support_count,
                base_z,
                table_plane,
            )
            return [candidate]

        if object_support_count < self.yolo_min_points_in_box:
            candidate = self.make_bbox_center_oriented_grasp(
                box_points,
                heights,
                box_pixels,
                detection,
                normal,
                offset,
            )
            if candidate is not None:
                candidate["planner"] = "bbox_center_oriented_fallback"
                self.apply_bbox_center_camera_offset(candidate)
                self.log_bbox_center_fallback(
                    detection,
                    object_support_count,
                    "object-support point count is below yolo_min_points_in_box",
                )
                self.finalize_yolo_candidate(
                    candidate,
                    detection,
                    int(box_points.shape[0]),
                    object_support_count,
                    base_z,
                    table_plane,
                )
                return [candidate]
            self.get_logger().warn(
                "Skipping YOLO detection after local Z cleanup: "
                f"class={detection['class_name']}, points={box_points.shape[0]}"
            )
            return []

        clusters = cluster_points_xy(
            box_points,
            self.cluster_tolerance,
            self.min_cluster_points,
            self.max_cluster_points,
        )
        if not clusters:
            if box_points.shape[0] < self.min_cluster_points:
                candidate = self.make_bbox_center_oriented_grasp(
                    box_points,
                    heights,
                    box_pixels,
                    detection,
                    normal,
                    offset,
                )
                if candidate is not None:
                    candidate["planner"] = "bbox_center_oriented_fallback"
                    self.apply_bbox_center_camera_offset(candidate)
                    self.log_bbox_center_fallback(
                        detection,
                        int(box_points.shape[0]),
                        "cleaned YOLO-box point count is below min_cluster_points",
                    )
                    self.finalize_yolo_candidate(
                        candidate,
                        detection,
                        int(box_points.shape[0]),
                        object_support_count,
                        base_z,
                        table_plane,
                    )
                    return [candidate]
                self.get_logger().warn(
                    f"No point-cloud clusters inside {detection['class_name']} box"
                )
                return []
            clusters = [np.arange(box_points.shape[0])]

        candidates = []
        for cluster_indices in clusters:
            cluster_points = box_points[cluster_indices]
            cluster_heights = heights[cluster_indices]
            cluster_pixels = box_pixels[cluster_indices]
            if cluster_points.shape[0] < self.yolo_min_points_in_box:
                continue

            if self.yolo_grasp_planner == "bbox_narrow_side":
                candidate = self.make_bbox_narrow_side_grasp(
                    cluster_points,
                    cluster_heights,
                    cluster_pixels,
                    detection,
                    normal,
                    offset,
                )
            elif self.yolo_grasp_planner == "parallel_jaw_fit":
                candidate = self.make_parallel_jaw_fit_grasp(
                    cluster_points,
                    cluster_heights,
                    cluster_pixels,
                    detection,
                    normal,
                    offset,
                )
            elif self.yolo_grasp_planner == "real_pc_pca":
                candidate = self.make_real_pc_pca_grasp(
                    cluster_points,
                    cluster_heights,
                    cluster_pixels,
                    detection,
                    normal,
                    offset,
                )
            elif self.yolo_grasp_planner == "bbox_center_oriented":
                candidate = self.make_bbox_center_oriented_grasp(
                    cluster_points,
                    cluster_heights,
                    cluster_pixels,
                    detection,
                    normal,
                    offset,
                )
                if candidate is not None:
                    self.apply_bbox_center_camera_offset(candidate)
            else:
                candidate = make_grasp_from_cluster(
                    cluster_points,
                    cluster_heights,
                    cluster_pixels,
                    normal,
                    offset,
                    self.top_surface_thickness,
                    self.min_top_surface_points,
                    self._motion_frame,
                    self.gripper_closing_axis,
                )
            if candidate is None:
                continue
            self.finalize_yolo_candidate(
                candidate,
                detection,
                int(box_points.shape[0]),
                object_support_count,
                base_z,
                table_plane,
            )
            candidates.append(candidate)

        if not candidates:
            candidate = self.make_bbox_center_oriented_grasp(
                box_points,
                heights,
                box_pixels,
                detection,
                normal,
                offset,
            )
            if candidate is not None:
                candidate["planner"] = "bbox_center_oriented_fallback"
                self.apply_bbox_center_camera_offset(candidate)
                self.log_bbox_center_fallback(
                    detection,
                    int(box_points.shape[0]),
                    "real_pc_pca did not produce a grasp candidate",
                )
                self.finalize_yolo_candidate(
                    candidate,
                    detection,
                    int(box_points.shape[0]),
                    object_support_count,
                    base_z,
                    table_plane,
                )
                candidates.append(candidate)
            else:
                self.get_logger().warn(
                    "YOLO box did not produce a grasp candidate: "
                    f"class={detection['class_name']}, points={box_points.shape[0]}"
                )
        return candidates

    def apply_bbox_center_camera_offset(self, candidate):
        if not self.use_robot_pose_for_camera:
            return

        if len(self.camera_offset_xyzrpy) != 6:
            return

        current_offset = np.asarray(self.camera_offset_xyzrpy[:3], dtype=float)
        target_offset = np.asarray(BBOX_CENTER_CAMERA_OFFSET_XYZRPY[:3], dtype=float)
        delta_tcp = target_offset - current_offset
        if np.linalg.norm(delta_tcp) < 1e-9:
            return

        tcp_pose = self.wait_for_tcp_pose()
        if tcp_pose is None:
            self.get_logger().warn(
                "Could not apply bbox_center_oriented camera-offset delta; "
                "no TCP pose available"
            )
            return

        tcp_q = (
            tcp_pose.pose.orientation.x,
            tcp_pose.pose.orientation.y,
            tcp_pose.pose.orientation.z,
            tcp_pose.pose.orientation.w,
        )
        delta_base = delta_tcp @ quaternion_to_matrix(tcp_q).T

        pose = candidate["pose"].pose.position
        pose.x += float(delta_base[0])
        pose.y += float(delta_base[1])
        pose.z += float(delta_base[2])

        finger_points = candidate.get("finger_points")
        if finger_points is not None:
            candidate["finger_points"] = finger_points + delta_base.astype(np.float32)

        self.get_logger().error(
            "Applied bbox_center_oriented camera offset dynamically: "
            f"current={list(self.camera_offset_xyzrpy)}, "
            f"target={BBOX_CENTER_CAMERA_OFFSET_XYZRPY}, "
            f"delta_base=({delta_base[0]:.3f}, {delta_base[1]:.3f}, {delta_base[2]:.3f})"
        )

    def log_bbox_center_fallback(self, detection, point_count, reason):
        message = (
            "Falling back from real_pc_pca to bbox_center_oriented: "
            f"class={detection['class_name']}, "
            f"points={point_count}, "
            f"yolo_min_points_in_box={self.yolo_min_points_in_box}, "
            f"min_cluster_points={self.min_cluster_points}, "
            f"min_top_surface_points={self.min_top_surface_points}, "
            f"reason={reason}"
        )
        if self.yolo_grasp_planner == "real_pc_pca":
            self.get_logger().error(message)
        else:
            self.get_logger().warn(message)

    def finalize_yolo_candidate(
        self,
        candidate,
        detection,
        box_point_count,
        object_support_count,
        local_base_z,
        table_plane,
    ):
        candidate["plane_normal"] = np.array([0.0, 0.0, 1.0], dtype=float)
        image_detection = detection.get("image_detection", detection)
        candidate["detection"] = image_detection
        candidate["class_name"] = detection["class_name"]
        candidate["class_id"] = detection["class_id"]
        candidate["confidence"] = detection["confidence"]
        candidate["bbox_xyxy"] = detection.get("image_xyxy", detection["xyxy"])
        candidate["cloud_bbox_xyxy"] = detection["xyxy"]
        candidate.setdefault("planner", self.yolo_grasp_planner)
        candidate["box_point_count"] = box_point_count
        candidate["object_support_point_count"] = object_support_count
        candidate["local_base_z"] = local_base_z
        if table_plane is not None:
            table_normal, table_offset = table_plane
            pose = candidate["pose"].pose.position
            candidate["table_z"] = table_z_at_xy(
                pose.x,
                pose.y,
                table_normal,
                table_offset,
            )

    def make_bbox_narrow_side_grasp(
        self,
        cluster_points,
        cluster_heights,
        cluster_pixels,
        detection,
        plane_normal,
        plane_offset,
    ):
        top_height = float(np.max(cluster_heights))
        top_mask = cluster_heights >= top_height - self.top_surface_thickness
        top_points = cluster_points[top_mask]
        top_pixels = cluster_pixels[top_mask]
        if top_points.shape[0] < self.min_top_surface_points:
            return None

        center = top_points.mean(axis=0)
        grasp_axis = bbox_narrow_axis_3d(
            cluster_points,
            cluster_pixels,
            detection["xyxy"],
        )
        if grasp_axis is None:
            self.get_logger().warn(
                "Could not map YOLO box narrow side into 3D; "
                "falling back to PCA grasp for this detection"
            )
            fallback = make_grasp_from_cluster(
                cluster_points,
                cluster_heights,
                cluster_pixels,
                plane_normal,
                plane_offset,
                self.top_surface_thickness,
                self.min_top_surface_points,
                self._motion_frame,
                self.gripper_closing_axis,
            )
            if fallback is not None:
                fallback["planner"] = "pca_fallback_from_bbox_narrow_side"
            return fallback

        if grasp_axis[0] < 0.0:
            grasp_axis = -grasp_axis
        long_axis = np.array([-grasp_axis[1], grasp_axis[0], 0.0], dtype=float)
        orientation = top_down_closing_axis_quaternion(
            grasp_axis,
            plane_normal,
            self.gripper_closing_axis,
        )

        pose = PoseStamped()
        pose.header.frame_id = self._motion_frame
        pose.pose.position.x = float(center[0])
        pose.pose.position.y = float(center[1])
        pose.pose.position.z = float(center[2])
        pose.pose.orientation.x = orientation[0]
        pose.pose.orientation.y = orientation[1]
        pose.pose.orientation.z = orientation[2]
        pose.pose.orientation.w = orientation[3]

        finger_points, finger_pixels = planned_finger_points(
            top_points,
            top_pixels,
            center,
            grasp_axis,
        )
        short_extent = float(np.ptp(top_points @ grasp_axis))
        long_extent = float(np.ptp(top_points @ long_axis))
        score = float(top_points.shape[0]) + 100.0 * short_extent
        self.get_logger().info(
            "Generated bbox-narrow-side grasp: "
            f"class={detection['class_name']}, "
            f"bbox_w={float(detection['xyxy'][2] - detection['xyxy'][0]):.1f}, "
            f"bbox_h={float(detection['xyxy'][3] - detection['xyxy'][1]):.1f}, "
            f"center=({center[0]:.3f}, {center[1]:.3f}, {center[2]:.3f}), "
            f"axis=({grasp_axis[0]:.3f}, {grasp_axis[1]:.3f}, {grasp_axis[2]:.3f})"
        )
        return {
            "pose": pose,
            "grasp_axis": grasp_axis,
            "long_axis": long_axis,
            "short_axis": grasp_axis,
            "short_extent": short_extent,
            "long_extent": long_extent,
            "gripper_closing_axis": self.gripper_closing_axis,
            "score": score,
            "top_point_count": top_points.shape[0],
            "top_pixels": top_pixels,
            "finger_points": finger_points,
            "finger_pixels": finger_pixels,
            "table_z": table_z_at_xy(
                center[0],
                center[1],
                plane_normal,
                plane_offset,
            ),
            "height_above_table": top_height,
            "planner": "bbox_narrow_side",
        }

    def make_real_pc_pca_grasp(
        self,
        cluster_points,
        cluster_heights,
        cluster_pixels,
        detection,
        plane_normal,
        plane_offset,
    ):
        candidate = make_grasp_from_cluster(
            cluster_points,
            cluster_heights,
            cluster_pixels,
            plane_normal,
            plane_offset,
            self.top_surface_thickness,
            self.min_top_surface_points,
            self._motion_frame,
            self.gripper_closing_axis,
        )
        if candidate is None:
            return None

        candidate["planner"] = "real_pc_pca"
        grasp_axis = candidate["grasp_axis"]
        self.get_logger().info(
            "Generated real-pc PCA grasp inside YOLO box: "
            f"class={detection['class_name']}, "
            f"score={candidate['score']:.1f}, "
            f"axis=({grasp_axis[0]:.3f}, {grasp_axis[1]:.3f}, {grasp_axis[2]:.3f})"
        )
        return candidate

    def make_bbox_center_oriented_grasp(
        self,
        points,
        heights,
        pixels,
        detection,
        plane_normal,
        plane_offset,
    ):
        if points.shape[0] == 0 or pixels.shape[0] == 0:
            return None

        center = bbox_center_point_3d(points, pixels, detection["xyxy"])
        grasp_axis = bbox_narrow_axis_3d(
            points,
            pixels,
            detection["xyxy"],
            min_side_points=1,
        )
        if center is None or grasp_axis is None:
            self.get_logger().warn(
                "Could not map YOLO box center/orientation into 3D: "
                f"class={detection['class_name']}, points={points.shape[0]}"
            )
            return None

        if grasp_axis[0] < 0.0:
            grasp_axis = -grasp_axis
        long_axis = np.array([-grasp_axis[1], grasp_axis[0], 0.0], dtype=float)
        orientation = top_down_closing_axis_quaternion(
            grasp_axis,
            plane_normal,
            self.gripper_closing_axis,
        )

        pose = PoseStamped()
        pose.header.frame_id = self._motion_frame
        pose.pose.position.x = float(center[0])
        pose.pose.position.y = float(center[1])
        pose.pose.position.z = float(center[2])
        pose.pose.orientation.x = orientation[0]
        pose.pose.orientation.y = orientation[1]
        pose.pose.orientation.z = orientation[2]
        pose.pose.orientation.w = orientation[3]

        projections = points @ grasp_axis
        if projections.shape[0] >= 2 and float(np.ptp(projections)) > 1e-6:
            low, high = np.percentile(projections, [5.0, 95.0])
            half_width = max(0.01, float(high - low) * 0.5)
        else:
            half_width = 0.01
        finger_points = np.array(
            [
                center - half_width * grasp_axis,
                center + half_width * grasp_axis,
            ],
            dtype=np.float32,
        )
        finger_pixels = nearest_pixels_for_points(points, pixels, finger_points)

        short_extent = float(max(2.0 * half_width, 0.0))
        long_extent = float(np.ptp(points @ long_axis)) if points.shape[0] >= 2 else 0.0
        top_height = float(np.max(heights)) if heights.shape[0] > 0 else 0.0
        score = float(points.shape[0]) + 100.0 * short_extent

        self.get_logger().info(
            "Generated bbox-center oriented grasp: "
            f"class={detection['class_name']}, "
            f"points={points.shape[0]}, "
            f"bbox_w={float(detection['xyxy'][2] - detection['xyxy'][0]):.1f}, "
            f"bbox_h={float(detection['xyxy'][3] - detection['xyxy'][1]):.1f}, "
            "center_source=nearest_transformed_points_to_bbox_center, "
            f"center=({center[0]:.3f}, {center[1]:.3f}, {center[2]:.3f}), "
            f"axis=({grasp_axis[0]:.3f}, {grasp_axis[1]:.3f}, {grasp_axis[2]:.3f})"
        )
        return {
            "pose": pose,
            "grasp_axis": grasp_axis,
            "long_axis": long_axis,
            "short_axis": grasp_axis,
            "short_extent": short_extent,
            "long_extent": long_extent,
            "gripper_closing_axis": self.gripper_closing_axis,
            "score": score,
            "top_point_count": int(points.shape[0]),
            "top_pixels": pixels,
            "finger_points": finger_points,
            "finger_pixels": finger_pixels,
            "table_z": table_z_at_xy(
                center[0],
                center[1],
                plane_normal,
                plane_offset,
            ),
            "height_above_table": top_height,
            "planner": "bbox_center_oriented",
        }

    def make_parallel_jaw_fit_grasp(
        self,
        cluster_points,
        cluster_heights,
        cluster_pixels,
        detection,
        plane_normal,
        plane_offset,
    ):
        top_height = float(np.max(cluster_heights))
        top_mask = cluster_heights >= top_height - self.top_surface_thickness
        top_points = cluster_points[top_mask]
        top_pixels = cluster_pixels[top_mask]
        if top_points.shape[0] < self.min_top_surface_points:
            return None

        bbox_center = bbox_center_point_3d(
            cluster_points,
            cluster_pixels,
            detection["xyxy"],
        )
        if bbox_center is None:
            self.get_logger().warn(
                "Could not map YOLO box center into 3D; "
                "falling back to PCA grasp for this detection"
            )
            fallback = make_grasp_from_cluster(
                cluster_points,
                cluster_heights,
                cluster_pixels,
                plane_normal,
                plane_offset,
                self.top_surface_thickness,
                self.min_top_surface_points,
                self._motion_frame,
                self.gripper_closing_axis,
            )
            if fallback is not None:
                fallback["planner"] = "pca_fallback_from_parallel_jaw_fit"
            return fallback

        centered_xy = top_points[:, :2] - bbox_center[:2]
        best = self.find_best_parallel_jaw_line(centered_xy)
        if best is None:
            self.get_logger().warn(
                "Could not find a valid parallel-jaw fit; "
                "falling back to PCA grasp for this detection"
            )
            fallback = make_grasp_from_cluster(
                cluster_points,
                cluster_heights,
                cluster_pixels,
                plane_normal,
                plane_offset,
                self.top_surface_thickness,
                self.min_top_surface_points,
                self._motion_frame,
                self.gripper_closing_axis,
            )
            if fallback is not None:
                fallback["planner"] = "pca_fallback_from_parallel_jaw_fit"
            return fallback

        raw_grasp_axis = np.array(
            [best["axis"][0], best["axis"][1], 0.0],
            dtype=float,
        )
        raw_tangent_axis = np.array(
            [best["tangent"][0], best["tangent"][1], 0.0],
            dtype=float,
        )

        # The sampled line passes through the YOLO bounding-box center. The grasp point
        # can still slide along that line to sit between the fitted jaw contacts.
        center = bbox_center.copy()
        center[:2] = (
            bbox_center[:2]
            + best["center_u"] * raw_grasp_axis[:2]
            + best["offset_v"] * raw_tangent_axis[:2]
        )
        center[2] = float(np.mean(top_points[best["strip_mask"], 2]))

        grasp_axis = raw_grasp_axis.copy()
        tangent_axis = raw_tangent_axis.copy()
        if grasp_axis[0] < 0.0:
            grasp_axis = -grasp_axis
        if tangent_axis[0] < 0.0:
            tangent_axis = -tangent_axis

        orientation = top_down_closing_axis_quaternion(
            grasp_axis,
            plane_normal,
            self.gripper_closing_axis,
        )

        pose = PoseStamped()
        pose.header.frame_id = self._motion_frame
        pose.pose.position.x = float(center[0])
        pose.pose.position.y = float(center[1])
        pose.pose.position.z = float(center[2])
        pose.pose.orientation.x = orientation[0]
        pose.pose.orientation.y = orientation[1]
        pose.pose.orientation.z = orientation[2]
        pose.pose.orientation.w = orientation[3]

        finger_points = np.array(
            [
                center - 0.5 * best["width"] * grasp_axis,
                center + 0.5 * best["width"] * grasp_axis,
            ],
            dtype=np.float32,
        )
        finger_pixels = nearest_pixels_for_points(
            top_points,
            top_pixels,
            finger_points,
        )
        short_extent = float(best["width"])
        long_extent = float(np.ptp(top_points[best["strip_mask"]] @ tangent_axis))

        self.get_logger().info(
            "Generated parallel-jaw-fit grasp: "
            f"class={detection['class_name']}, "
            f"width={best['width']:.3f}, "
            f"score={best['score']:.1f}, "
            f"axis=({grasp_axis[0]:.3f}, {grasp_axis[1]:.3f}, {grasp_axis[2]:.3f})"
        )
        return {
            "pose": pose,
            "grasp_axis": grasp_axis,
            "long_axis": tangent_axis,
            "short_axis": grasp_axis,
            "short_extent": short_extent,
            "long_extent": long_extent,
            "gripper_closing_axis": self.gripper_closing_axis,
            "score": float(best["score"]),
            "top_point_count": top_points.shape[0],
            "top_pixels": top_pixels,
            "finger_points": finger_points,
            "finger_pixels": finger_pixels,
            "table_z": table_z_at_xy(
                center[0],
                center[1],
                plane_normal,
                plane_offset,
            ),
            "height_above_table": top_height,
            "planner": "parallel_jaw_fit",
        }

    def find_best_parallel_jaw_line(self, centered_xy):
        if centered_xy.shape[0] < self.min_top_surface_points:
            return None

        best = None
        angles = np.linspace(
            0.0,
            np.pi,
            self.parallel_jaw_angle_samples,
            endpoint=False,
        )
        for angle in angles:
            axis = np.array([np.cos(angle), np.sin(angle)], dtype=float)
            tangent = np.array([-axis[1], axis[0]], dtype=float)
            u_values = centered_xy @ axis
            v_values = centered_xy @ tangent
            if np.ptp(u_values) < self.parallel_jaw_min_width:
                continue

            offsets = np.array([0.0], dtype=float)

            for offset_v in offsets:
                strip_mask = np.abs(v_values - offset_v) <= self.parallel_jaw_line_band
                strip_count = int(np.count_nonzero(strip_mask))
                if strip_count < self.min_top_surface_points:
                    continue

                strip_u = u_values[strip_mask]
                low_u, high_u = np.percentile(strip_u, [5.0, 95.0])
                width = float(high_u - low_u)
                if (
                    width < self.parallel_jaw_min_width
                    or width > self.parallel_jaw_max_width
                ):
                    continue

                left_count = int(np.count_nonzero(
                    np.abs(strip_u - low_u) <= self.parallel_jaw_contact_band
                ))
                right_count = int(np.count_nonzero(
                    np.abs(strip_u - high_u) <= self.parallel_jaw_contact_band
                ))
                if left_count == 0 or right_count == 0:
                    continue

                balance = min(left_count, right_count) / max(left_count, right_count)
                width_margin = self.parallel_jaw_max_width - width
                score = (
                    float(strip_count)
                    + 8.0 * float(left_count + right_count)
                    + 20.0 * float(balance)
                    + 50.0 * float(width_margin)
                )
                if best is None or score > best["score"]:
                    best = {
                        "axis": axis,
                        "tangent": tangent,
                        "offset_v": float(offset_v),
                        "low_u": float(low_u),
                        "high_u": float(high_u),
                        "center_u": float((low_u + high_u) * 0.5),
                        "width": width,
                        "score": score,
                        "strip_mask": strip_mask,
                    }

        return best

    def detect_objects(self, image):
        detection_image, roi_origin = crop_image_to_roi(image, self.yolo_roi_xywh)
        results = self.yolo_model.predict(
            source=detection_image,
            imgsz=self.yolo_imgsz,
            conf=self.yolo_conf,
            iou=self.yolo_iou,
            verbose=False,
        )
        if not results:
            return []

        names = getattr(results[0], "names", None) or getattr(self.yolo_model, "names", {})
        detections = []
        boxes = getattr(results[0], "boxes", None)
        if boxes is None:
            return detections

        for box in boxes:
            class_id = int(box.cls[0].item())
            class_name = normalize_class_name(names, self.yolo_class_names, class_id)
            if class_name.lower() not in self.yolo_allowed_classes:
                continue
            xyxy = box.xyxy[0].detach().cpu().numpy().astype(float)
            xyxy[[0, 2]] += roi_origin[0]
            xyxy[[1, 3]] += roi_origin[1]
            detections.append(
                {
                    "class_id": class_id,
                    "class_name": class_name.lower(),
                    "confidence": float(box.conf[0].item()),
                    "xyxy": xyxy,
                }
            )

        detections.sort(key=lambda detection: detection["confidence"], reverse=True)
        self.get_logger().info(
            "YOLO detections: "
            + ", ".join(
                f"{d['class_name']}({d['confidence']:.2f})" for d in detections
            )
        )
        return detections

    def candidate_sort_key(self, candidate):
        if self.yolo_prefer_high_confidence:
            return (candidate["confidence"], candidate["score"])
        return (candidate["score"], candidate["confidence"])

    def execute_grasp_candidate(self, candidate):
        class_name = candidate.get("class_name", "").lower()
        place_target = self.class_place_targets.get(class_name)
        if place_target is None:
            self.get_logger().error(
                f"No place target configured for class '{class_name}'"
            )
            return False

        self.get_logger().info(
            "Using class-specific place target: "
            f"class={class_name}, mode={self.class_place_mode}, target={place_target}"
        )
        pose = candidate["pose"]
        point = (
            pose.pose.position.x,
            pose.pose.position.y,
            pose.pose.position.z,
        )
        if self.enforce_workspace_bounds and not self.point_in_workspace(point):
            self.get_logger().error(
                "Detected grasp is outside workspace bounds in "
                f"{self._motion_frame}: "
                f"x={point[0]:.3f}, y={point[1]:.3f}, z={point[2]:.3f}"
            )
            return False
        return self.execute_pick_place_with_candidate(candidate, place_target)

    def execute_pick_place_with_candidate(self, candidate, place_target):
        detected_grasp_pose = candidate["pose"]
        point = (
            detected_grasp_pose.pose.position.x,
            detected_grasp_pose.pose.position.y,
            detected_grasp_pose.pose.position.z,
        )
        if self.use_detected_grasp_orientation:
            q = self.closest_symmetric_grasp_orientation(
                detected_grasp_pose.pose.orientation
            )
        else:
            q_values = quaternion_from_euler(*self.tool_orientation_rpy)
            q = Quaternion()
            q.x, q.y, q.z, q.w = q_values

        grasp_z = self.grasp_z_for_candidate(candidate, point)

        grasp_pose = PoseStamped()
        grasp_pose.header.frame_id = self._motion_frame
        grasp_pose.pose.position.x = point[0]
        grasp_pose.pose.position.y = point[1]
        grasp_pose.pose.position.z = grasp_z
        grasp_pose.pose.orientation = q

        hover_pose = PoseStamped()
        hover_pose.header.frame_id = self._motion_frame
        hover_pose.pose.position.x = point[0]
        hover_pose.pose.position.y = point[1]
        hover_pose.pose.position.z = grasp_z + self.approach_offset_z
        hover_pose.pose.orientation = q

        lift_pose = PoseStamped()
        lift_pose.header.frame_id = self._motion_frame
        lift_pose.pose.position.x = point[0]
        lift_pose.pose.position.y = point[1]
        lift_pose.pose.position.z = grasp_z + self.lift_distance_z + 0.2
        lift_pose.pose.orientation = q

        place_hover_pose = PoseStamped()
        place_hover_pose.header.frame_id = self._motion_frame
        place_x, place_y, place_z = self.place_xyz(
            point,
            grasp_z,
            place_target,
        )
        place_hover_pose.pose.position.x = place_x
        place_hover_pose.pose.position.y = place_y
        place_hover_pose.pose.position.z = place_z
        place_hover_pose.pose.orientation = q

        if not self.point_in_workspace((place_x, place_y, place_z)):
            self.get_logger().warn(
                "Class place target is outside configured workspace bounds in "
                f"{self._motion_frame}: x={place_x:.3f}, "
                f"y={place_y:.3f}, z={place_z:.3f}"
            )

        self.get_logger().info(
            "Planned YOLO point-cloud pick-place: "
            f"class={candidate.get('class_name', 'unknown')}, "
            f"object_height={candidate.get('height_above_table', float('nan')):.3f}, "
            f"grasp_z={grasp_z:.3f}, "
            f"place=({place_x:.3f}, {place_y:.3f}, {place_z:.3f})"
        )
        return self.execute_pose_sequence(
            hover_pose,
            grasp_pose,
            lift_pose,
            place_hover_pose,
        )

    def place_xyz(self, point, grasp_z, place_target):
        if self.class_place_mode == "absolute":
            return tuple(float(value) for value in place_target)
        return (
            point[0] + place_target[0],
            point[1] + place_target[1],
            grasp_z + self.lift_distance_z + place_target[2],
        )

    def grasp_z_for_candidate(self, candidate, point):
        regular_grasp_z = point[2] + self.grasp_offset_z
        if not self.thin_object_grasp_enabled:
            return regular_grasp_z

        object_height = candidate.get("height_above_table")
        height_reference_z, reference_label = self.thin_object_height_reference(
            candidate,
            object_height,
        )

        if object_height is None or height_reference_z is None:
            return regular_grasp_z
        if object_height >= self.thin_object_height_threshold:
            return regular_grasp_z

        # Thin/flat objects are often detected from a top surface only. The
        # reference is chosen to match the height source, and the clearance is
        # still a tool0/TCP clearance, so tune it to the gripper geometry.
        clamped_grasp_z = float(height_reference_z) + self.thin_object_table_clearance
        self.get_logger().info(
            "Applying thin-object grasp height clamp: "
            f"height={float(object_height):.3f} < "
            f"threshold={self.thin_object_height_threshold:.3f}, "
            f"reference={reference_label}, "
            f"reference_z={float(height_reference_z):.3f}, "
            f"regular_z={regular_grasp_z:.3f}, "
            f"clamped_z={clamped_grasp_z:.3f}"
        )
        return clamped_grasp_z

    def thin_object_height_reference(self, candidate, object_height):
        local_base_z = candidate.get("local_base_z")
        table_z = candidate.get("table_z")
        if table_z is None:
            return local_base_z, "local_box_base"
        if local_base_z is None:
            return table_z, "ransac_table"

        # YOLO candidates compute height_above_table from the local box base.
        # If the global RANSAC plane lands far from that same support surface,
        # using it can send the TCP below the reachable/table workspace.
        max_expected_gap = max(0.10, float(object_height or 0.0) + 0.05)
        reference_gap = abs(float(table_z) - float(local_base_z))
        if reference_gap > max_expected_gap:
            self.get_logger().warn(
                "Ignoring inconsistent RANSAC table height for thin-object clamp: "
                f"ransac_z={float(table_z):.3f}, "
                f"local_base_z={float(local_base_z):.3f}, "
                f"gap={reference_gap:.3f}"
            )
            return local_base_z, "local_box_base"

        return table_z, "ransac_table"

    def display_detected_grasp(self, candidate):
        if not self.display_grasp:
            return
        if self.latest_image is None:
            self.get_logger().warn("No camera image received yet; cannot draw grasp")
            return

        image = self.latest_image.copy()
        draw_roi_overlay(image, self.yolo_roi_xywh)
        detection = candidate.get("detection")
        if detection is not None:
            draw_detection_box(image, detection, selected=True)
        if candidate.get("planner") == "bbox_narrow_side":
            draw_bbox_narrow_side_overlay(image, candidate)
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

    def display_yolo_overlay(self, image, detections, selected_detection):
        if not self.display_grasp:
            return

        canvas = image.copy()
        draw_roi_overlay(canvas, self.yolo_roi_xywh)
        for detection in detections:
            draw_detection_box(
                canvas,
                detection,
                selected=detection is selected_detection,
            )
        try:
            cv2.imshow(self.display_window_name, canvas)
            cv2.waitKey(1)
        except cv2.error as exc:
            self.get_logger().warn(f"Could not display YOLO overlay: {exc}")


def default_model_path():
    return "src/RecyclingRobot/Yolo/best.pt"


def string_list_from_parameter(value, parameter_name):
    if isinstance(value, str):
        value = ast.literal_eval(value)
    try:
        return [str(item).strip() for item in value]
    except TypeError as exc:
        raise ValueError(f"{parameter_name} must be a string list") from exc


def roi_from_parameter(value, parameter_name):
    roi = float_list_from_parameter(value, parameter_name)
    if len(roi) != 4:
        raise ValueError(f"{parameter_name} must have 4 values: [x, y, width, height]")
    return roi


def crop_image_to_roi(image, roi_xywh):
    x_min, y_min, x_max, y_max = roi_bounds_for_image(image, roi_xywh)
    if x_min == 0 and y_min == 0 and x_max == image.shape[1] and y_max == image.shape[0]:
        return image, (0.0, 0.0)
    return image[y_min:y_max, x_min:x_max], (float(x_min), float(y_min))


def roi_bounds_for_image(image, roi_xywh):
    height, width = image.shape[:2]
    x, y, roi_width, roi_height = roi_xywh
    if roi_width <= 0.0 or roi_height <= 0.0:
        return 0, 0, width, height

    x_min = max(0, min(width - 1, int(round(x))))
    y_min = max(0, min(height - 1, int(round(y))))
    x_max = max(x_min + 1, min(width, int(round(x + roi_width))))
    y_max = max(y_min + 1, min(height, int(round(y + roi_height))))
    return x_min, y_min, x_max, y_max


def clamp_scaling_factor(value, parameter_name):
    try:
        scaling = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{parameter_name} must be numeric") from exc
    return max(0.0, min(1.0, scaling))


def normalize_grasp_planner(value):
    planner = str(value).strip().lower()
    aliases = {
        "current": "pca",
        "pca": "pca",
        "bbox": "bbox_narrow_side",
        "bbox_narrow": "bbox_narrow_side",
        "bbox_narrow_side": "bbox_narrow_side",
        "yolo_bbox": "bbox_narrow_side",
        "parallel_jaw": "parallel_jaw_fit",
        "parallel_jaw_fit": "parallel_jaw_fit",
        "jaw_fit": "parallel_jaw_fit",
        "real_pc": "real_pc_pca",
        "real_pc_pca": "real_pc_pca",
        "pc_pca": "real_pc_pca",
        "pc_grasp": "real_pc_pca",
        "bbox_center": "bbox_center_oriented",
        "bbox_center_oriented": "bbox_center_oriented",
        "bbox_oriented": "bbox_center_oriented",
        "yolo_center": "bbox_center_oriented",
    }
    if planner not in aliases:
        raise ValueError(
            "yolo_grasp_planner must be one of: "
            "pca, bbox_narrow_side, parallel_jaw_fit, real_pc_pca, "
            "bbox_center_oriented"
        )
    return aliases[planner]


def normalize_place_mode(value):
    mode = str(value).strip().lower()
    if mode in ("translation", "relative", "offset"):
        return "translation"
    if mode in ("absolute", "base", "base_frame", "xyz"):
        return "absolute"
    raise ValueError("class_place_mode must be 'translation' or 'absolute'")


def bbox_narrow_axis_3d(points, pixels, xyxy, min_side_points=3):
    x_min, y_min, x_max, y_max = xyxy
    width = float(x_max - x_min)
    height = float(y_max - y_min)
    if width <= 1.0 or height <= 1.0:
        return None

    pixel_axis_values = pixels[:, 0] if width <= height else pixels[:, 1]
    low, high = np.percentile(pixel_axis_values, [20.0, 80.0])
    low_points = points[pixel_axis_values <= low]
    high_points = points[pixel_axis_values >= high]
    if (
        low_points.shape[0] < min_side_points
        or high_points.shape[0] < min_side_points
    ):
        return None

    axis = high_points.mean(axis=0) - low_points.mean(axis=0)
    axis[2] = 0.0
    norm = np.linalg.norm(axis)
    if norm < 1e-6:
        return None
    return axis / norm


def bbox_center_point_3d(points, pixels, xyxy):
    if points.shape[0] == 0 or pixels.shape[0] == 0:
        return None

    x_min, y_min, x_max, y_max = xyxy
    center_pixel = np.array(
        [
            0.5 * float(x_min + x_max),
            0.5 * float(y_min + y_max),
        ],
        dtype=float,
    )
    pixel_distances = np.linalg.norm(pixels.astype(float) - center_pixel, axis=1)
    nearest_count = min(points.shape[0], 12)
    if nearest_count <= 0:
        return None
    nearest_indices = np.argpartition(pixel_distances, nearest_count - 1)[
        :nearest_count
    ]
    return np.median(points[nearest_indices], axis=0)


def normalize_class_name(names, fallback_names, class_id):
    if isinstance(names, dict) and class_id in names:
        return str(names[class_id])
    if isinstance(names, (list, tuple)) and 0 <= class_id < len(names):
        return str(names[class_id])
    if 0 <= class_id < len(fallback_names):
        return str(fallback_names[class_id])
    return str(class_id)


def pixels_in_box(pixels, xyxy, padding):
    x_min, y_min, x_max, y_max = xyxy
    return (
        (pixels[:, 0] >= x_min - padding)
        & (pixels[:, 0] <= x_max + padding)
        & (pixels[:, 1] >= y_min - padding)
        & (pixels[:, 1] <= y_max + padding)
    )


def nearest_pixels_for_points(points, pixels, query_points):
    if points.shape[0] == 0 or pixels.shape[0] == 0:
        return None

    nearest = []
    for query in query_points:
        distances = np.linalg.norm(points - query, axis=1)
        nearest.append(pixels[int(np.argmin(distances))])
    return np.asarray(nearest, dtype=np.float32)


def draw_detection_box(image, detection, selected=False):
    x_min, y_min, x_max, y_max = np.round(detection["xyxy"]).astype(int)
    color = (0, 255, 0) if selected else (255, 160, 0)
    cv2.rectangle(image, (x_min, y_min), (x_max, y_max), color, 2)
    label = f"{detection['class_name']} {detection['confidence']:.2f}"
    cv2.putText(
        image,
        label,
        (x_min, max(18, y_min - 6)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        color,
        2,
        cv2.LINE_AA,
    )


def draw_roi_overlay(image, roi_xywh):
    x_min, y_min, x_max, y_max = roi_bounds_for_image(image, roi_xywh)
    color = (0, 255, 255)
    cv2.rectangle(image, (x_min, y_min), (x_max - 1, y_max - 1), color, 2)
    cv2.putText(
        image,
        "YOLO ROI",
        (x_min + 6, min(image.shape[0] - 8, y_min + 22)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        color,
        2,
        cv2.LINE_AA,
    )


def draw_bbox_narrow_side_overlay(image, candidate):
    xyxy = candidate.get("bbox_xyxy")
    if xyxy is None:
        return

    x_min, y_min, x_max, y_max = np.round(xyxy).astype(int)
    width = x_max - x_min
    height = y_max - y_min
    center_x = int(round((x_min + x_max) * 0.5))
    center_y = int(round((y_min + y_max) * 0.5))
    color = (0, 255, 255)

    if width <= height:
        start = (x_min, center_y)
        end = (x_max, center_y)
    else:
        start = (center_x, y_min)
        end = (center_x, y_max)

    cv2.line(image, start, end, color, 4)
    cv2.circle(image, (center_x, center_y), 6, color, -1)
    cv2.putText(
        image,
        "bbox narrow-side grasp",
        (x_min, min(image.shape[0] - 8, y_max + 20)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        color,
        2,
        cv2.LINE_AA,
    )


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor()
    try:
        node = RealYoloPointCloudPickPlace()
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
