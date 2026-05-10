import importlib
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from geometry_msgs.msg import PointStamped
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import TransformException

from ur_move_merlab.pick_and_lift_test import SimpleTaskManager
from ur_move_merlab.pick_and_lift_test import apply_transform
from ur_move_merlab.pick_and_lift_test import normalize_quaternion
from ur_move_merlab.pick_and_lift_test import rotate_vector
from ur_move_merlab.pick_and_lift_test import set_top_down_gripper_orientation
from ur_move_merlab.pick_and_lift_test import wait_for_success
from ur_move_merlab.pick_and_lift_test import wait_for_trajectory_execution


class SimpleGraspingTaskManager(SimpleTaskManager):
    def __init__(self):
        super().__init__()
        self.declare_parameter("find_objects_action", "find_objects")
        self.declare_parameter("find_objects_timeout_sec", 30.0)
        self.declare_parameter("use_detected_grasp_orientation", True)
        self.declare_parameter("display_grasp", True)
        self.declare_parameter("display_grasp_wait_sec", 3.0)
        self.declare_parameter("display_window_name", "simple_grasping_grasp")

        self.find_objects_action = self.get_parameter("find_objects_action").value
        self.find_objects_timeout_sec = self.get_parameter("find_objects_timeout_sec").value
        self.use_detected_grasp_orientation = self.get_parameter(
            "use_detected_grasp_orientation"
        ).value
        self.display_grasp = self.get_parameter("display_grasp").value
        self.display_grasp_wait_sec = self.get_parameter("display_grasp_wait_sec").value
        self.display_window_name = self.get_parameter("display_window_name").value

        self.FindGraspableObjects = load_find_graspable_objects_action()
        self.find_objects_client = ActionClient(
            self,
            self.FindGraspableObjects,
            self.find_objects_action,
        )

        self.get_logger().info(
            f"Waiting for simple_grasping action server on {self.find_objects_action}"
        )

    def find_best_grasp_pose(self):
        if not self.find_objects_client.wait_for_server(
            timeout_sec=self.find_objects_timeout_sec
        ):
            self.get_logger().error(
                f"simple_grasping action server not available: {self.find_objects_action}"
            )
            return None

        goal = self.FindGraspableObjects.Goal()
        goal.plan_grasps = True

        send_goal_future = self.find_objects_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("simple_grasping goal was rejected")
            return None

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()
        if result is None:
            self.get_logger().error("simple_grasping returned no result")
            return None

        grasp_pose = select_best_grasp_pose(result.result)
        if grasp_pose is None:
            self.get_logger().error("simple_grasping found no grasp poses")
            return None

        self.get_logger().info(
            f"Selected simple_grasping pose in {grasp_pose.header.frame_id}: "
            f"x={grasp_pose.pose.position.x:.3f}, "
            f"y={grasp_pose.pose.position.y:.3f}, "
            f"z={grasp_pose.pose.position.z:.3f}"
        )
        return grasp_pose


def load_find_graspable_objects_action():
    try:
        action_module = importlib.import_module("grasping_msgs.action")
        return action_module.FindGraspableObjects
    except (AttributeError, ImportError) as exc:
        raise RuntimeError(
            "grasping_msgs is not available. Install simple_grasping/grasping_msgs "
            "and run the simple_grasping basic_grasping_perception_node before this node."
        ) from exc


def select_best_grasp_pose(result):
    best_grasp = None
    best_quality = float("-inf")

    for graspable_object in result.objects:
        for grasp in graspable_object.grasps:
            quality = grasp.grasp_quality
            if best_grasp is None or quality > best_quality:
                best_grasp = grasp
                best_quality = quality

    if best_grasp is None:
        return None

    return best_grasp.grasp_pose


def transform_grasp_pose(node, grasp_pose_stamped, timeout_sec=5.0):
    source_frame = grasp_pose_stamped.header.frame_id
    if not source_frame:
        node.get_logger().warn(
            f"Grasp pose has no frame_id; assuming it is already in {node.target_frame}"
        )
        return grasp_pose_stamped.pose

    if source_frame == node.target_frame:
        return grasp_pose_stamped.pose

    end_time = time.monotonic() + timeout_sec
    while rclpy.ok() and time.monotonic() < end_time:
        if node.tf_buffer.can_transform(node.target_frame, source_frame, Time()):
            try:
                transform = node.tf_buffer.lookup_transform(
                    node.target_frame,
                    source_frame,
                    Time(),
                )
            except TransformException as exc:
                node.get_logger().warn(f"TF lookup failed: {exc}")
                return None

            return apply_pose_transform(grasp_pose_stamped.pose, transform)

        rclpy.spin_once(node, timeout_sec=0.1)

    node.get_logger().error(
        f"Could not transform grasp pose from {source_frame} to {node.target_frame}"
    )
    return None


def apply_pose_transform(pose, transform_stamped):
    point = PointStamped()
    point.point = pose.position
    transformed_position = apply_transform(point, transform_stamped)

    transformed_pose = Pose()
    transformed_pose.position.x = transformed_position[0]
    transformed_pose.position.y = transformed_position[1]
    transformed_pose.position.z = transformed_position[2]

    transform = transform_stamped.transform
    transformed_orientation = multiply_quaternions(
        (
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z,
            transform.rotation.w,
        ),
        (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ),
    )
    (
        transformed_pose.orientation.x,
        transformed_pose.orientation.y,
        transformed_pose.orientation.z,
        transformed_pose.orientation.w,
    ) = transformed_orientation

    return transformed_pose


def multiply_quaternions(q1, q2):
    x1, y1, z1, w1 = normalize_quaternion(q1)
    x2, y2, z2, w2 = normalize_quaternion(q2)

    return normalize_quaternion(
        (
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        )
    )


def display_grasp_pose(node, pose):
    if not node.display_grasp:
        return

    canvas = make_grasp_canvas(pose)
    try:
        cv2.imshow(node.display_window_name, canvas)
        deadline = time.monotonic() + node.display_grasp_wait_sec
        while rclpy.ok() and time.monotonic() < deadline:
            cv2.waitKey(30)
            rclpy.spin_once(node, timeout_sec=0.0)
    except cv2.error as exc:
        node.get_logger().warn(f"Could not display OpenCV grasp window: {exc}")


def make_grasp_canvas(pose):
    canvas = np.full((520, 980, 3), 245, dtype=np.uint8)
    draw_panel(
        canvas,
        origin=(250, 290),
        title="Top view: base_link X/Y",
        horizontal_label="+X",
        vertical_label="+Y",
        pose=pose,
        axes=("x", "y"),
    )
    draw_panel(
        canvas,
        origin=(735, 390),
        title="Side view: base_link X/Z",
        horizontal_label="+X",
        vertical_label="+Z",
        pose=pose,
        axes=("x", "z"),
    )

    cv2.putText(
        canvas,
        (
            f"grasp pose base_link: x={pose.position.x:.3f}, "
            f"y={pose.position.y:.3f}, z={pose.position.z:.3f}"
        ),
        (25, 485),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (20, 20, 20),
        2,
        cv2.LINE_AA,
    )
    return canvas


def draw_panel(canvas, origin, title, horizontal_label, vertical_label, pose, axes):
    x0, y0 = origin
    scale = 220.0
    panel_left = x0 - 220
    panel_top = y0 - 250
    panel_right = x0 + 220
    panel_bottom = y0 + 80

    cv2.rectangle(canvas, (panel_left, panel_top), (panel_right, panel_bottom), (210, 210, 210), 1)
    cv2.putText(
        canvas,
        title,
        (panel_left + 10, panel_top + 30),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (20, 20, 20),
        2,
        cv2.LINE_AA,
    )

    for value in np.arange(-0.8, 0.81, 0.2):
        px = int(x0 + value * scale)
        py = int(y0 - value * scale)
        cv2.line(canvas, (px, panel_top + 45), (px, panel_bottom - 10), (230, 230, 230), 1)
        cv2.line(canvas, (panel_left + 10, py), (panel_right - 10, py), (230, 230, 230), 1)

    cv2.arrowedLine(canvas, (panel_left + 20, y0), (panel_right - 20, y0), (80, 80, 80), 2)
    cv2.arrowedLine(canvas, (x0, panel_bottom - 20), (x0, panel_top + 50), (80, 80, 80), 2)
    cv2.putText(canvas, horizontal_label, (panel_right - 65, y0 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (80, 80, 80), 2)
    cv2.putText(canvas, vertical_label, (x0 + 10, panel_top + 70), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (80, 80, 80), 2)

    center = project_pose_point(pose.position, axes, origin, scale)
    cv2.circle(canvas, center, 7, (0, 120, 255), -1)

    draw_pose_axis(canvas, pose, axes, origin, scale, (1.0, 0.0, 0.0), (0, 0, 220), "gx")
    draw_pose_axis(canvas, pose, axes, origin, scale, (0.0, 1.0, 0.0), (0, 170, 0), "gy")
    draw_pose_axis(canvas, pose, axes, origin, scale, (0.0, 0.0, 1.0), (220, 0, 0), "gz")


def draw_pose_axis(canvas, pose, axes, origin, scale, local_axis, color, label):
    axis = rotate_vector(
        local_axis,
        (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ),
    )
    start = project_pose_point(pose.position, axes, origin, scale)
    end_point = Pose().position
    end_point.x = pose.position.x + 0.12 * axis[0]
    end_point.y = pose.position.y + 0.12 * axis[1]
    end_point.z = pose.position.z + 0.12 * axis[2]
    end = project_pose_point(end_point, axes, origin, scale)
    cv2.arrowedLine(canvas, start, end, color, 2, tipLength=0.25)
    cv2.putText(canvas, label, (end[0] + 4, end[1] - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)


def project_pose_point(point, axes, origin, scale):
    values = {
        "x": point.x,
        "y": point.y,
        "z": point.z,
    }
    horizontal = values[axes[0]]
    vertical = values[axes[1]]
    return (
        int(origin[0] + horizontal * scale),
        int(origin[1] - vertical * scale),
    )


def move_to_initial_configuration(task_manager):
    trajectory_time_from_start = [3]
    future = task_manager.sendTrajMultiPoint(
        [[-3.14, -1.67, -0.55, -1.39, 1.39, 0.0]],
        time_from_start=trajectory_time_from_start,
    )
    if not wait_for_success(task_manager, future, "Joint trajectory request"):
        return False

    wait_for_trajectory_execution(task_manager, trajectory_time_from_start)
    return True


def execute_grasp_and_lift(task_manager, grasp_pose):
    target_pose = transform_grasp_pose(task_manager, grasp_pose)
    if target_pose is None:
        return False

    target_pose.position.z += task_manager.grasp_approach_offset_z
    if not task_manager.use_detected_grasp_orientation:
        set_top_down_gripper_orientation(target_pose)

    task_manager.get_logger().info(
        f"Target grasp pose in {task_manager.target_frame}: "
        f"x={target_pose.position.x:.3f}, "
        f"y={target_pose.position.y:.3f}, "
        f"z={target_pose.position.z:.3f}"
    )
    display_grasp_pose(task_manager, target_pose)

    future = task_manager.sendPose(target_pose)
    if not wait_for_success(task_manager, future, "Cartesian grasp pose request"):
        return False

    task_manager.closeGripper()
    end_time = time.monotonic() + task_manager.gripper_close_wait_sec
    while rclpy.ok() and time.monotonic() < end_time:
        rclpy.spin_once(task_manager, timeout_sec=0.1)

    lift_pose = Pose()
    lift_pose.position.x = target_pose.position.x
    lift_pose.position.y = target_pose.position.y
    lift_pose.position.z = target_pose.position.z + task_manager.lift_height
    lift_pose.orientation = target_pose.orientation

    task_manager.get_logger().info(
        f"Lifting object to {task_manager.target_frame}: "
        f"x={lift_pose.position.x:.3f}, "
        f"y={lift_pose.position.y:.3f}, "
        f"z={lift_pose.position.z:.3f}"
    )

    future = task_manager.sendPose(lift_pose)
    return wait_for_success(task_manager, future, "Lift pose request")


def main():
    rclpy.init()
    try:
        task_manager = SimpleGraspingTaskManager()
    except RuntimeError as exc:
        print(exc)
        rclpy.shutdown()
        return

    if not move_to_initial_configuration(task_manager):
        task_manager.destroy_node()
        rclpy.shutdown()
        return

    grasp_pose = task_manager.find_best_grasp_pose()
    if grasp_pose is not None:
        execute_grasp_and_lift(task_manager, grasp_pose)

    task_manager.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
