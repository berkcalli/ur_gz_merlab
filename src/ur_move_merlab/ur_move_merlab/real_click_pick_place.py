import ast
import math
import time
from importlib import import_module

import rclpy
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import PointStamped, Pose, PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from rclpy.duration import Duration as RclpyDuration
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener
from rclpy.action import ActionClient
from control_msgs.action import GripperCommand
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.msg import OrientationConstraint
from moveit_msgs.msg import PositionConstraint
from moveit_msgs.srv import GetCartesianPath
from moveit_msgs.action import ExecuteTrajectory
from shape_msgs.msg import SolidPrimitive

from ur_move_merlab.pick_and_lift_test import apply_transform, rotate_vector


class URScriptPublisherRobot:
    def __init__(self, publisher, logger):
        self.publisher = publisher
        self.logger = logger

    def send_program(self, program):
        msg = String()
        msg.data = program
        self.publisher.publish(msg)
        self.logger.info("Published Robotiq URScript command")

    def close(self):
        pass


def quaternion_from_euler(roll, pitch, yaw):
    half_roll = roll * 0.5
    half_pitch = pitch * 0.5
    half_yaw = yaw * 0.5

    cr = math.cos(half_roll)
    sr = math.sin(half_roll)
    cp = math.cos(half_pitch)
    sp = math.sin(half_pitch)
    cy = math.cos(half_yaw)
    sy = math.sin(half_yaw)

    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def quaternion_from_rotvec(rx, ry, rz):
    angle = math.sqrt(rx * rx + ry * ry + rz * rz)
    if angle < 1e-12:
        return 0.0, 0.0, 0.0, 1.0

    scale = math.sin(angle * 0.5) / angle
    return (
        rx * scale,
        ry * scale,
        rz * scale,
        math.cos(angle * 0.5),
    )


def float_list_from_parameter(value, parameter_name):
    if isinstance(value, str):
        value = ast.literal_eval(value)

    try:
        return [float(item) for item in value]
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{parameter_name} must be a numeric list") from exc


class RealClickPickPlace(Node):
    def __init__(self, node_name="real_click_pick_place"):
        super().__init__(node_name)
        self.get_logger().info("Initializing RealClickPickPlace node")
        self.declare_parameter("sample_point_topic", "/sample_point")
        self.declare_parameter("target_frame", "base_link")
        self.declare_parameter("camera_to_robot_tf_timeout_sec", 5.0)
        self.declare_parameter("use_robot_pose_for_camera", True)
        self.declare_parameter(
            "camera_offset_xyzrpy",
            [0.08, 0.0, 0.0, 0.0, 0.0, math.pi / 2.0],
        )
        self.declare_parameter("camera_points_are_optical_frame", True)
        self.declare_parameter("tcp_pose_topic", "/tcp_pose_broadcaster/pose")
        self.declare_parameter("tcp_pose_timeout_sec", 5.0)
        self.declare_parameter("execute_motion", False)
        self.declare_parameter("run_once", False)
        self.declare_parameter("move_to_initial_pose_on_startup", True)
        self.declare_parameter(
            "initial_pose_xyzrpy",
            [-0.591, -0.011, 0.211, 0.0047, 0.9994, -0.0299, 0.0148],
        )
        self.declare_parameter("initial_pose_frame", "base")
        self.declare_parameter("initial_pose_rotation_format", "xyzw")
        self.declare_parameter("initial_pose_delay_sec", 2.0)
        self.declare_parameter("initial_pose_ready_timeout_sec", 60.0)
        self.declare_parameter("initial_pose_position_tolerance", 0.005)
        self.declare_parameter("initial_pose_orientation_tolerance", 0.05)
        self.declare_parameter("move_group_action_name", "/move_action")
        self.declare_parameter("controller_manager", "/controller_manager")
        self.declare_parameter("tcp_xyzrpy", [0.0, 0.0, 0.12, 0.0, 0.0, 0.0])
        self.declare_parameter("payload_mass", 0.5)
        self.declare_parameter("payload_cog", [0.0, 0.0, 0.0])
        self.declare_parameter("approach_offset_z", 0.12)
        self.declare_parameter("grasp_offset_z", 0.03)
        self.declare_parameter("lift_distance_z", 0.10)
        self.declare_parameter("place_translation", [0.15, 0.0, 0.0])
        self.declare_parameter("enforce_workspace_bounds", True)
        self.declare_parameter("controller_name", "scaled_joint_trajectory_controller")
        self.declare_parameter("move_acc", 0.4)
        self.declare_parameter("move_vel", 0.3)
        self.declare_parameter("tool_orientation_rpy", [0.041, -3.19, -0.113])
        self.declare_parameter("workspace_min", [-0.8, -0.6, -0.1])
        self.declare_parameter("workspace_max", [0.8, 0.6, 0.7])
        self.declare_parameter("gripper_settle_sec", 0.25)
        self.declare_parameter("use_gripper", False)
        self.declare_parameter("gripper_backend", "urx")
        self.declare_parameter("gripper_robot_ip", "192.168.1.2")
        self.declare_parameter("urscript_command_topic", "/urscript_interface/script_command")
        self.declare_parameter(
            "resend_robot_program_service",
            "/io_and_status_controller/resend_robot_program",
        )
        self.declare_parameter("resend_robot_program_after_gripper", True)
        self.declare_parameter(
            "gripper_action_name", "/robotiq_gripper_controller/gripper_cmd"
        )
        self.declare_parameter("gripper_open_position", 0.0)
        self.declare_parameter("gripper_closed_position", 0.8)
        self.declare_parameter("robot_tf_ready_timeout_sec", 15.0)

        self.sample_point_topic = self.get_parameter("sample_point_topic").value
        self.target_frame = self.get_parameter("target_frame").value
        self.camera_to_robot_tf_timeout_sec = self.get_parameter(
            "camera_to_robot_tf_timeout_sec"
        ).value
        self.use_robot_pose_for_camera = self.get_parameter(
            "use_robot_pose_for_camera"
        ).value
        self.camera_offset_xyzrpy = list(
            self.get_parameter("camera_offset_xyzrpy").value
        )
        self.camera_points_are_optical_frame = self.get_parameter(
            "camera_points_are_optical_frame"
        ).value
        self.tcp_pose_topic = self.get_parameter("tcp_pose_topic").value
        self.tcp_pose_timeout_sec = float(self.get_parameter("tcp_pose_timeout_sec").value)
        self.execute_motion = self.get_parameter("execute_motion").value
        self.run_once = self.get_parameter("run_once").value
        self.move_to_initial_pose_on_startup = self.get_parameter(
            "move_to_initial_pose_on_startup"
        ).value
        self.initial_pose_xyzrpy = float_list_from_parameter(
            self.get_parameter("initial_pose_xyzrpy").value,
            "initial_pose_xyzrpy",
        )
        self.initial_pose_rotation_format = (
            self.get_parameter("initial_pose_rotation_format").value
        )
        self.initial_pose_frame = self.get_parameter("initial_pose_frame").value
        self.initial_pose_delay_sec = float(
            self.get_parameter("initial_pose_delay_sec").value
        )
        self.initial_pose_ready_timeout_sec = float(
            self.get_parameter("initial_pose_ready_timeout_sec").value
        )
        self.initial_pose_position_tolerance = float(
            self.get_parameter("initial_pose_position_tolerance").value
        )
        self.initial_pose_orientation_tolerance = float(
            self.get_parameter("initial_pose_orientation_tolerance").value
        )
        self.move_group_action_name = self.get_parameter("move_group_action_name").value
        self.controller_manager = self.get_parameter("controller_manager").value
        self.tcp_xyzrpy = list(self.get_parameter("tcp_xyzrpy").value)
        self.payload_mass = self.get_parameter("payload_mass").value
        self.payload_cog = list(self.get_parameter("payload_cog").value)
        self.approach_offset_z = self.get_parameter("approach_offset_z").value
        self.grasp_offset_z = self.get_parameter("grasp_offset_z").value
        self.lift_distance_z = self.get_parameter("lift_distance_z").value
        self.place_translation = list(self.get_parameter("place_translation").value)
        self.enforce_workspace_bounds = self.get_parameter("enforce_workspace_bounds").value
        self.move_acc = self.get_parameter("move_acc").value
        self.move_vel = self.get_parameter("move_vel").value
        self.tool_orientation_rpy = list(self.get_parameter("tool_orientation_rpy").value)
        self.workspace_min = list(self.get_parameter("workspace_min").value)
        self.workspace_max = list(self.get_parameter("workspace_max").value)
        self.gripper_settle_sec = self.get_parameter("gripper_settle_sec").value
        self.use_gripper = self.get_parameter("use_gripper").value
        self.gripper_backend = str(
            self.get_parameter("gripper_backend").value
        ).strip().lower()
        self.gripper_robot_ip = self.get_parameter("gripper_robot_ip").value
        self.urscript_command_topic = self.get_parameter("urscript_command_topic").value
        self.resend_robot_program_service = self.get_parameter(
            "resend_robot_program_service"
        ).value
        self.resend_robot_program_after_gripper = self.get_parameter(
            "resend_robot_program_after_gripper"
        ).value
        self.gripper_action_name = self.get_parameter("gripper_action_name").value
        self.gripper_open_position = float(
            self.get_parameter("gripper_open_position").value
        )
        self.gripper_closed_position = float(
            self.get_parameter("gripper_closed_position").value
        )
        self._gripper_is_open = None
        self._allow_next_gripper_close = False
        self.robot_tf_ready_timeout_sec = self.get_parameter(
            "robot_tf_ready_timeout_sec"
        ).value
        self.controller_name = self.get_parameter("controller_name").value
        self._cb_group = ReentrantCallbackGroup()
        self.executing = False
        self.completed = False
        self._last_tcp_pose = None
        self._motion_frame = self.target_frame
        self._urx_robot = None
        self._urx_gripper = None
        self._urx_gripper_activated = False
        self._urscript_pub = None
        self.resend_robot_program_client = None

        self.get_logger().warn("Parameters declared")

        # Initialize MoveIt interfaces via ROS 2 service/action APIs
        self.compute_cartesian_path_client = self.create_client(
            GetCartesianPath,
            "/compute_cartesian_path",
            callback_group=self._cb_group,
        )
        self.execute_trajectory_action = ActionClient(
            self,
            ExecuteTrajectory,
            "/execute_trajectory",
            callback_group=self._cb_group,
        )
        self.move_group_action = ActionClient(
            self,
            MoveGroup,
            self.move_group_action_name,
            callback_group=self._cb_group,
        )
        self.list_controllers_client = self.create_client(
            ListControllers,
            f"{self.controller_manager}/list_controllers",
            callback_group=self._cb_group,
        )
        self.get_logger().warn("Waiting for MoveIt service/action interfaces")
        self.compute_cartesian_path_client.wait_for_service(timeout_sec=10.0)
        self.execute_trajectory_action.wait_for_server(timeout_sec=10.0)
        self.move_group_action.wait_for_server(timeout_sec=10.0)
        self.get_logger().warn("MoveIt interfaces are available")
        self.gripper_client = None
        if self.gripper_backend == "action":
            self.gripper_client = ActionClient(
                self,
                GripperCommand,
                self.gripper_action_name,
                callback_group=self._cb_group,
            )
            self.get_logger().warn(
                f"Gripper action client set up on {self.gripper_action_name}"
            )
        elif self.gripper_backend == "urx":
            self._urscript_pub = self.create_publisher(
                String,
                self.urscript_command_topic,
                10,
            )
            self.resend_robot_program_client = self.create_client(
                Trigger,
                self.resend_robot_program_service,
                callback_group=self._cb_group,
            )
            self.get_logger().warn(
                "Using URX Robotiq gripper scripts through "
                f"{self.urscript_command_topic}"
            )
        elif self.use_gripper:
            self.get_logger().error(
                "Unsupported gripper_backend "
                f"'{self.gripper_backend}'. Use 'urx' or 'action'."
            )
        self._last_joint_state = None
        self._joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self._joint_state_cb,
            10,
            callback_group=self._cb_group,
        )
        self._tcp_pose_sub = self.create_subscription(
            PoseStamped,
            self.tcp_pose_topic,
            self._tcp_pose_cb,
            10,
            callback_group=self._cb_group,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        sample_point_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.sample_point_sub = self.create_subscription(
            PointStamped,
            self.sample_point_topic,
            self.sample_point_callback,
            sample_point_qos,
            callback_group=self._cb_group,
        )

        self.get_logger().info(f"Waiting for clicked points on {self.sample_point_topic}")
        self.get_logger().info(f"Transforming clicked points into {self.target_frame}")
        self.initial_pose_timer = None
        if self.move_to_initial_pose_on_startup:
            self.initial_pose_timer = self.create_timer(
                self.initial_pose_delay_sec,
                self.initial_pose_timer_callback,
                callback_group=self._cb_group,
            )
            self.get_logger().info(
                "Initial pose move scheduled: "
                f"pose={self.initial_pose_xyzrpy}, "
                f"frame={self.initial_pose_frame}, "
                f"rotation_format={self.initial_pose_rotation_format}, "
                f"delay={self.initial_pose_delay_sec:.1f} sec"
            )
        if self.use_robot_pose_for_camera:
            self.get_logger().info(
                "Using UR TCP pose topic "
                f"{self.tcp_pose_topic} plus camera_offset_xyzrpy "
                f"{self.camera_offset_xyzrpy} to transform clicked points"
            )
            if self.camera_points_are_optical_frame:
                self.get_logger().info(
                    "Converting camera optical points to tool-aligned camera body "
                    "coordinates: optical (x, y, z) -> body (z, -x, -y)"
                )
        if not self.execute_motion:
            self.get_logger().warn(
                "execute_motion is false; the node will log the planned motion but not move the robot"
            )
        if not self.use_gripper:
            self.get_logger().warn(
                "use_gripper is false; arm motion will run without opening/closing the gripper"
            )

    def initial_pose_timer_callback(self):
        if self.initial_pose_timer is not None:
            self.initial_pose_timer.cancel()

        if self.executing:
            self.get_logger().warn("Skipping initial pose move because another motion is active")
            return

        self.executing = True
        try:
            self.move_to_initial_pose()
        finally:
            self.executing = False

    def move_to_initial_pose(self):
        if self.initial_pose_rotation_format == "xyzw":
            expected_values = 7
            expected_description = "[x, y, z, qx, qy, qz, qw]"
        else:
            expected_values = 6
            expected_description = "[x, y, z, rx, ry, rz]"

        if len(self.initial_pose_xyzrpy) != expected_values:
            self.get_logger().error(
                f"initial_pose_xyzrpy must have {expected_values} values: "
                f"{expected_description}"
            )
            return False

        x, y, z = self.initial_pose_xyzrpy[:3]
        rotation_values = self.initial_pose_xyzrpy[3:]
        if self.initial_pose_rotation_format == "xyzw":
            q = tuple(rotation_values)
        elif self.initial_pose_rotation_format == "rotvec":
            rx, ry, rz = rotation_values
            q = quaternion_from_rotvec(rx, ry, rz)
        elif self.initial_pose_rotation_format == "rpy":
            rx, ry, rz = rotation_values
            q = quaternion_from_euler(rx, ry, rz)
        else:
            self.get_logger().error(
                "initial_pose_rotation_format must be 'xyzw', 'rotvec', or 'rpy'"
            )
            return False

        initial_pose = PoseStamped()
        initial_pose.header.frame_id = self.initial_pose_frame
        initial_pose.pose.position.x = float(x)
        initial_pose.pose.position.y = float(y)
        initial_pose.pose.position.z = float(z)
        initial_pose.pose.orientation.x = q[0]
        initial_pose.pose.orientation.y = q[1]
        initial_pose.pose.orientation.z = q[2]
        initial_pose.pose.orientation.w = q[3]

        self.get_logger().info(
            "Moving to initial pose: "
            f"frame={initial_pose.header.frame_id}, "
            f"xyz=({x:.3f}, {y:.3f}, {z:.3f}), "
            f"rotation={tuple(round(value, 4) for value in rotation_values)}, "
            f"rotation_format={self.initial_pose_rotation_format}"
        )

        if not self.execute_motion:
            self.get_logger().warn(
                "execute_motion is false; initial pose move was logged but not executed"
            )
            return False

        if not self.wait_for_motion_ready(self.initial_pose_ready_timeout_sec):
            self.get_logger().error("Motion stack is not ready for initial pose move")
            return False

        self.log_current_end_effector_pose("before initial pose move")

        if not self._plan_and_execute_pose_goal(initial_pose):
            self.get_logger().error("Failed to move to initial pose")
            return False

        self.get_logger().info("Initial pose move completed")
        return True

    def log_current_end_effector_pose(self, context):
        tcp_pose = self.wait_for_tcp_pose()
        if tcp_pose is None:
            self.get_logger().warn(f"No end-effector pose available {context}")
            return

        position = tcp_pose.pose.position
        orientation = tcp_pose.pose.orientation
        self.get_logger().info(
            f"End-effector pose {context}: "
            f"frame={tcp_pose.header.frame_id}, "
            f"position=({position.x:.3f}, {position.y:.3f}, {position.z:.3f}), "
            f"orientation_xyzw=({orientation.x:.4f}, {orientation.y:.4f}, "
            f"{orientation.z:.4f}, {orientation.w:.4f})"
        )

    def wait_for_motion_ready(self, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            if self._last_joint_state is None:
                time.sleep(0.2)
                continue

            if self.is_controller_active(self.controller_name, timeout_sec=1.0):
                return True

            self.get_logger().warn(
                f"Waiting for controller {self.controller_name} to become active"
            )
            time.sleep(1.0)

        return False

    def is_controller_active(self, controller_name, timeout_sec=1.0):
        if not self.list_controllers_client.wait_for_service(timeout_sec=timeout_sec):
            return False

        future = self.list_controllers_client.call_async(ListControllers.Request())
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)

        if not future.done() or future.result() is None:
            return False

        for controller in future.result().controller:
            if controller.name == controller_name:
                return controller.state == "active"
        return False

    def wait_for_robot_tf(self):
        deadline = time.monotonic() + self.robot_tf_ready_timeout_sec
        last_error = None

        while rclpy.ok() and time.monotonic() < deadline:
            if self.tf_buffer.can_transform(self.target_frame, "tool0", Time()):
                return True
            try:
                self.tf_buffer.lookup_transform(self.target_frame, "tool0", Time())
            except TransformException as exc:
                last_error = exc
            time.sleep(0.1)

        joint_state_hint = "no /joint_states received"
        if self._last_joint_state is not None:
            joint_state_hint = (
                "last /joint_states joints: " + ", ".join(self._last_joint_state.name[:6])
            )

        self.get_logger().error(
            f"Robot TF {self.target_frame}->tool0 is not connected after "
            f"{self.robot_tf_ready_timeout_sec:.1f} sec; {joint_state_hint}. "
            "Check that joint_state_broadcaster is active and publishing /joint_states."
        )
        if last_error is not None:
            self.get_logger().error(f"Last TF error: {last_error}")
        self.get_logger().error(f"Known TF frames:\n{self.tf_buffer.all_frames_as_string()}")
        return False

    def wait_for_tcp_pose(self):
        deadline = time.monotonic() + self.tcp_pose_timeout_sec
        while rclpy.ok() and self._last_tcp_pose is None and time.monotonic() < deadline:
            time.sleep(0.05)

        if self._last_tcp_pose is not None:
            return self._last_tcp_pose

        self.get_logger().error(
            f"No TCP pose received on {self.tcp_pose_topic} within "
            f"{self.tcp_pose_timeout_sec:.1f} sec. Check that tcp_pose_broadcaster is active."
        )
        return None

    def sample_point_callback(self, msg):
        if self.executing:
            self.get_logger().warn("Ignoring clicked point while motion is active")
            return
        if self.completed and self.run_once:
            self.get_logger().warn("Ignoring clicked point because run_once is true")
            return
        self.get_logger().info("""Received clicked point: """
            f"x={msg.point.x:.3f}, y={msg.point.y:.3f}, z={msg.point.z:.3f} in frame {msg.header.frame_id}" )
        

        point = self.transform_sample_point(msg)
        if point is None:
            return
        if self.enforce_workspace_bounds and not self.point_in_workspace(point):
            self.get_logger().error(
                "Clicked point is outside workspace bounds in "
                f"{self.target_frame}: x={point[0]:.3f}, y={point[1]:.3f}, z={point[2]:.3f}"
            )
            return

        self.executing = True
        try:
            self.completed = self.execute_pick_place(point)
        finally:
            self.executing = False

    def _joint_state_cb(self, msg):
        if msg.name:
            self._last_joint_state = msg

    def _tcp_pose_cb(self, msg):
        self._last_tcp_pose = msg

    def _ensure_urx_gripper(self) -> bool:
        if self._urx_gripper is not None:
            return True

        if self._urscript_pub is None:
            self.get_logger().error("URScript publisher was not initialized")
            return False

        try:
            robotiq_module = import_module("urx.robotiq_two_finger_gripper")
            gripper_class = robotiq_module.Robotiq_Two_Finger_Gripper
        except (ImportError, AttributeError) as exc:
            self.get_logger().error(
                "Could not import URX Robotiq gripper support. "
                "Make sure the python-urx package in this workspace is installed/sourced. "
                f"Import error: {exc}"
            )
            return False

        try:
            start = time.monotonic()
            while (
                rclpy.ok()
                and self._urscript_pub.get_subscription_count() == 0
                and time.monotonic() - start < 5.0
            ):
                time.sleep(0.05)

            if self._urscript_pub.get_subscription_count() == 0:
                self.get_logger().error(
                    "No subscriber on "
                    f"{self.urscript_command_topic}. Check that ur_robot_driver "
                    "urscript_interface is running."
                )
                return False

            self.get_logger().info(
                "Preparing Robotiq gripper script publisher on "
                f"{self.urscript_command_topic}"
            )
            self._urx_robot = URScriptPublisherRobot(
                self._urscript_pub,
                self.get_logger(),
            )
            self._urx_gripper = gripper_class(self._urx_robot)
            if hasattr(self._urx_gripper, "activate_gripper"):
                self._urx_gripper.activate_gripper()
                time.sleep(self.gripper_settle_sec)
            self._urx_gripper_activated = True
            self.get_logger().info("URX Robotiq gripper backend is ready")
            return True
        except Exception as exc:
            self.get_logger().error(
                "Failed to initialize URX Robotiq gripper backend: "
                f"{type(exc).__name__}: {exc}"
            )
            self.close_gripper_backend()
            return False

    def _send_urx_gripper_goal(self, position: float) -> bool:
        if not self._ensure_urx_gripper():
            return False

        midpoint = (self.gripper_open_position + self.gripper_closed_position) * 0.5
        try:
            if position <= midpoint:
                self.get_logger().info("Opening Robotiq gripper via URX")
                self._urx_gripper.open_gripper()
            else:
                self.get_logger().info("Closing Robotiq gripper via URX")
                self._urx_gripper.close_gripper()
            #time.sleep(self.gripper_settle_sec)
            if self.resend_robot_program_after_gripper:
                return self._resend_robot_program_after_urscript()
            return True
        except Exception as exc:
            self.get_logger().error(
                f"URX Robotiq gripper command failed: {type(exc).__name__}: {exc}"
            )
            return False

    def _resend_robot_program_after_urscript(self, timeout_sec: float = 10.0) -> bool:
        if self.resend_robot_program_client is None:
            self.get_logger().error("resend_robot_program client was not initialized")
            return False

        if not self.resend_robot_program_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error(
                "Service not available after gripper URScript interrupted External Control: "
                f"{self.resend_robot_program_service}. Make sure io_and_status_controller is active."
            )
            return False

        self.get_logger().warn(
            "Robotiq URScript interrupts the UR External Control program; "
            f"resending it via {self.resend_robot_program_service}"
        )
        future = self.resend_robot_program_client.call_async(Trigger.Request())
        start = time.monotonic()
        while rclpy.ok() and not future.done():
            if time.monotonic() - start > timeout_sec:
                self.get_logger().error("Timed out resending the UR robot program")
                return False
            time.sleep(0.05)

        result = future.result()
        if result is None or not result.success:
            message = "" if result is None else result.message
            self.get_logger().error(f"Failed to resend UR robot program: {message}")
            return False

        self.get_logger().info(f"UR robot program resent: {result.message}")
        time.sleep(0.2)
        return True

    def close_gripper_backend(self):
        if self._urx_robot is not None:
            try:
                self._urx_robot.close()
            except Exception as exc:
                self.get_logger().warn(
                    f"Failed to close URX gripper robot connection cleanly: {exc}"
                )
        self._urx_robot = None
        self._urx_gripper = None
        self._urx_gripper_activated = False

    def _send_gripper_goal(
        self,
        position: float,
        max_effort: float = 100.0,
        timeout_sec: float = 10.0,
    ) -> bool:
        if not self.use_gripper:
            self.get_logger().info(
                f"Skipping gripper command because use_gripper is false: position={position:.3f}"
            )
            return True

        midpoint = (self.gripper_open_position + self.gripper_closed_position) * 0.5
        requested_open = position <= midpoint
        if not requested_open and not self._allow_next_gripper_close:
            self.get_logger().warn(
                "Skipping gripper close command because it was not issued from the pick step"
            )
            return True
        self._allow_next_gripper_close = False

        if requested_open and self._gripper_is_open is True:
            self.get_logger().info(
                "Skipping redundant gripper open command because it is already open"
            )
            return True

        if self.gripper_backend == "urx":
            success = self._send_urx_gripper_goal(position)
            if success:
                self._gripper_is_open = requested_open
            return success

        if self.gripper_backend != "action":
            self.get_logger().error(
                f"Unsupported gripper_backend '{self.gripper_backend}'. Use 'urx' or 'action'."
            )
            return False

        if self.gripper_client is None:
            self.get_logger().error("Gripper action client was not initialized")
            return False

        if not self.gripper_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(
                f"Gripper action server not available on {self.gripper_action_name}"
            )
            return False

        gripper_goal = GripperCommand.Goal()
        gripper_goal.command.position = position
        gripper_goal.command.max_effort = max_effort

        send_goal_future = self.gripper_client.send_goal_async(gripper_goal)
        start = time.monotonic()
        while rclpy.ok() and not send_goal_future.done():
            if time.monotonic() - start > timeout_sec:
                self.get_logger().error("Gripper goal send timed out")
                return False
            time.sleep(0.05)

        goal_handle = send_goal_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Gripper goal rejected")
            return False

        result_future = goal_handle.get_result_async()
        start = time.monotonic()
        while rclpy.ok() and not result_future.done():
            if time.monotonic() - start > timeout_sec:
                self.get_logger().error("Gripper action timed out")
                return False
            time.sleep(0.05)

        result = result_future.result()
        if result is None:
            self.get_logger().error("Gripper result is None")
            return False

        self.get_logger().info("Gripper action completed")
        self._gripper_is_open = requested_open
        return True

    def _send_pick_gripper_close(self, max_effort: float) -> bool:
        self._allow_next_gripper_close = True
        return self._send_gripper_goal(
            position=self.gripper_closed_position,
            max_effort=max_effort,
        )

    def transform_sample_point(self, sample_point):
        if self.use_robot_pose_for_camera:
            return self.transform_sample_point_with_robot_pose(sample_point)

        source_frame = sample_point.header.frame_id
        if not source_frame:
            self.get_logger().warn(
                f"Sample point has no frame_id; assuming it is already in {self.target_frame}"
            )
            return sample_point.point.x, sample_point.point.y, sample_point.point.z

        if source_frame == self.target_frame:
            return sample_point.point.x, sample_point.point.y, sample_point.point.z

        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                Time(),
                timeout=RclpyDuration(seconds=self.camera_to_robot_tf_timeout_sec),
            )
        except TransformException as exc:
            self.get_logger().error(
                f"Could not transform sample point from {source_frame} "
                f"to {self.target_frame}: {exc}"
            )
            self.get_logger().error(f"Known TF frames:\n{self.tf_buffer.all_frames_as_string()}")
            return None

        return apply_transform(sample_point, transform)

    def transform_sample_point_with_robot_pose(self, sample_point):
        source_frame = sample_point.header.frame_id
        if not source_frame:
            self.get_logger().warn(
                "Sample point has no frame_id; unable to transform using robot pose."
            )
            return None

        if source_frame == self.target_frame:
            return sample_point.point.x, sample_point.point.y, sample_point.point.z

        if len(self.camera_offset_xyzrpy) != 6:
            self.get_logger().error(
                "camera_offset_xyzrpy must have 6 values: [x, y, z, roll, pitch, yaw]"
            )
            return None

        tcp_pose = self.wait_for_tcp_pose()
        if tcp_pose is None:
            return None

        try:
            camera_x, camera_y, camera_z, camera_roll, camera_pitch, camera_yaw = (
                self.camera_offset_xyzrpy
            )

            point_in_camera = (
                sample_point.point.x,
                sample_point.point.y,
                sample_point.point.z - 0.2,
            )
            point_rotated_to_tcp = self.rotate_vector_rpy(
                point_in_camera,
                (camera_roll, camera_pitch, camera_yaw),
            )
            point_in_tcp = (
                camera_x + point_rotated_to_tcp[0],
                camera_y + point_rotated_to_tcp[1],
                camera_z + point_rotated_to_tcp[2],
            )
            point_base_rotated = rotate_vector(
                point_in_tcp,
                (
                    tcp_pose.pose.orientation.x,
                    tcp_pose.pose.orientation.y,
                    tcp_pose.pose.orientation.z,
                    tcp_pose.pose.orientation.w,
                ),
            )
            point_base = (
                tcp_pose.pose.position.x + point_base_rotated[0],
                tcp_pose.pose.position.y + point_base_rotated[1],
                tcp_pose.pose.position.z + point_base_rotated[2],
            )
            self._motion_frame = tcp_pose.header.frame_id or self.target_frame
            self.get_logger().warn(
                "Latest UR TCP pose before camera transform: "
                f"frame={self._motion_frame}, "
                f"position=({tcp_pose.pose.position.x:.3f}, "
                f"{tcp_pose.pose.position.y:.3f}, "
                f"{tcp_pose.pose.position.z:.3f}), "
                f"orientation=({tcp_pose.pose.orientation.x:.4f}, "
                f"{tcp_pose.pose.orientation.y:.4f}, "
                f"{tcp_pose.pose.orientation.z:.4f}, "
                f"{tcp_pose.pose.orientation.w:.4f})"
            )
            self.get_logger().warn(
                "Transformed sample point using TCP-frame camera offset: "
                f"tcp_offset=({point_in_tcp[0]:.3f}, {point_in_tcp[1]:.3f}, {point_in_tcp[2]:.3f}), "
                f"camera_rpy=({camera_roll:.3f}, {camera_pitch:.3f}, {camera_yaw:.3f}), "
                f"camera=({sample_point.point.x:.3f}, {sample_point.point.y:.3f}, {sample_point.point.z:.3f}), "
                f"{self._motion_frame}=({point_base[0]:.3f}, {point_base[1]:.3f}, {point_base[2]:.3f})"
            )
            return float(point_base[0]), float(point_base[1]), float(point_base[2])
        except Exception as exc:
            self.get_logger().error(
                f"Failed to transform sample point using UR TCP pose: {exc}"
            )
            return None

    @staticmethod
    def optical_point_to_camera_body(point):
        x_right, y_down, z_forward = point
        return z_forward, -x_right, -y_down

    def rotate_vector_rpy(self, vector, rpy):
        x, y, z = vector
        roll, pitch, yaw = rpy

        cr = math.cos(roll)
        sr = math.sin(roll)
        cp = math.cos(pitch)
        sp = math.sin(pitch)
        cy = math.cos(yaw)
        sy = math.sin(yaw)

        r00 = cy * cp
        r01 = cy * sp * sr - sy * cr
        r02 = cy * sp * cr + sy * sr
        r10 = sy * cp
        r11 = sy * sp * sr + cy * cr
        r12 = sy * sp * cr - cy * sr
        r20 = -sp
        r21 = cp * sr
        r22 = cp * cr

        return (
            r00 * x + r01 * y + r02 * z,
            r10 * x + r11 * y + r12 * z,
            r20 * x + r21 * y + r22 * z,
        )

    def point_in_workspace(self, point):
        return all(
            self.workspace_min[index] <= point[index] <= self.workspace_max[index]
            for index in range(3)
        )

    def _compute_and_execute_cartesian_path(self, target_pose: PoseStamped) -> bool:
        request = GetCartesianPath.Request()
        request.header = target_pose.header
        request.start_state.is_diff = True
        request.group_name = "ur_manipulator"
        request.link_name = "tool0"
        request.waypoints = [target_pose.pose]
        request.max_step = 0.01
        request.jump_threshold = 0.0
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = self.move_vel
        request.max_acceleration_scaling_factor = self.move_acc

        self.get_logger().debug(
            f"Requesting Cartesian path for target pose in {target_pose.header.frame_id}"
        )
        future = self.compute_cartesian_path_client.call_async(request)
        start = time.monotonic()
        while rclpy.ok() and not future.done():
            if time.monotonic() - start > 10.0:
                self.get_logger().error("Cartesian path service call timed out")
                return False
            time.sleep(0.05)

        result = future.result()
        if result is None:
            self.get_logger().error("Cartesian path service call failed")
            return False

        if result.fraction < 0.9:
            self.get_logger().error(
                f"Cartesian path fraction too low: {result.fraction:.3f}"
            )
            return False

        goal = ExecuteTrajectory.Goal()
        goal.trajectory = result.solution
        goal.controller_names = [self.controller_name]

        goal_future = self.execute_trajectory_action.send_goal_async(goal)
        start = time.monotonic()
        while rclpy.ok() and not goal_future.done():
            if time.monotonic() - start > 10.0:
                self.get_logger().error("ExecuteTrajectory goal send timed out")
                return False
            time.sleep(0.05)

        goal_handle = goal_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("ExecuteTrajectory goal rejected")
            return False

        result_future = goal_handle.get_result_async()
        start = time.monotonic()
        while rclpy.ok() and not result_future.done():
            if time.monotonic() - start > 30.0:
                self.get_logger().error("ExecuteTrajectory result timed out")
                return False
            time.sleep(0.05)

        result = result_future.result()
        if result is None:
            self.get_logger().error("ExecuteTrajectory result is None")
            return False

        error_code = result.result.error_code.val
        if error_code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f"ExecuteTrajectory failed, MoveIt error code: {error_code}"
            )
            return False

        self.get_logger().info("Cartesian path execution completed")
        return True

    def _plan_and_execute_pose_goal(self, target_pose: PoseStamped) -> bool:
        goal_constraints = Constraints()
        goal_constraints.name = "initial_pose_goal"

        position_region = SolidPrimitive()
        position_region.type = SolidPrimitive.SPHERE
        position_region.dimensions = [self.initial_pose_position_tolerance]

        position_region_pose = Pose()
        position_region_pose.position = target_pose.pose.position
        position_region_pose.orientation.w = 1.0

        position_constraint = PositionConstraint()
        position_constraint.header = target_pose.header
        position_constraint.link_name = "tool0"
        position_constraint.constraint_region.primitives = [position_region]
        position_constraint.constraint_region.primitive_poses = [position_region_pose]
        position_constraint.weight = 1.0

        orientation_constraint = OrientationConstraint()
        orientation_constraint.header = target_pose.header
        orientation_constraint.link_name = "tool0"
        orientation_constraint.orientation = target_pose.pose.orientation
        orientation_constraint.absolute_x_axis_tolerance = self.initial_pose_orientation_tolerance
        orientation_constraint.absolute_y_axis_tolerance = self.initial_pose_orientation_tolerance
        orientation_constraint.absolute_z_axis_tolerance = self.initial_pose_orientation_tolerance
        orientation_constraint.parameterization = OrientationConstraint.ROTATION_VECTOR
        orientation_constraint.weight = 1.0

        goal_constraints.position_constraints = [position_constraint]
        goal_constraints.orientation_constraints = [orientation_constraint]

        goal = MoveGroup.Goal()
        goal.request.group_name = "ur_manipulator"
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 10.0
        goal.request.max_velocity_scaling_factor = self.move_vel
        goal.request.max_acceleration_scaling_factor = self.move_acc
        goal.request.start_state.is_diff = True
        goal.request.goal_constraints = [goal_constraints]
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3
        goal.planning_options.replan_delay = 0.5

        self.get_logger().info("Requesting MoveGroup plan and execution for initial pose")
        goal_future = self.move_group_action.send_goal_async(goal)
        start = time.monotonic()
        while rclpy.ok() and not goal_future.done():
            if time.monotonic() - start > 10.0:
                self.get_logger().error("MoveGroup goal send timed out")
                return False
            time.sleep(0.05)

        goal_handle = goal_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("MoveGroup goal rejected")
            return False

        result_future = goal_handle.get_result_async()
        start = time.monotonic()
        while rclpy.ok() and not result_future.done():
            if time.monotonic() - start > 60.0:
                self.get_logger().error("MoveGroup execution timed out")
                return False
            time.sleep(0.05)

        result = result_future.result()
        if result is None:
            self.get_logger().error("MoveGroup result is None")
            return False

        error_code = result.result.error_code.val
        if error_code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f"MoveGroup failed, MoveIt error code: {error_code}; "
                f"message: {result.result.error_code.message}"
            )
            return False

        self.get_logger().info("MoveGroup pose goal execution completed")
        return True

    def execute_pick_place(self, point):
        self.get_logger().info(
                "Pick and place started"
        )

        # Convert RPY to quaternion
        q = quaternion_from_euler(*self.tool_orientation_rpy)

        grasp_pose = PoseStamped()
        grasp_pose.header.frame_id = self._motion_frame
        grasp_pose.pose.position.x = point[0]
        grasp_pose.pose.position.y = point[1]
        grasp_pose.pose.position.z = point[2] + self.grasp_offset_z
        grasp_pose.pose.orientation.x = q[0]
        grasp_pose.pose.orientation.y = q[1]
        grasp_pose.pose.orientation.z = q[2]
        grasp_pose.pose.orientation.w = q[3]

        hover_pose = PoseStamped()
        hover_pose.header.frame_id = self._motion_frame
        hover_pose.pose.position.x = point[0]
        hover_pose.pose.position.y = point[1]
        hover_pose.pose.position.z = point[2] + self.grasp_offset_z + self.approach_offset_z
        hover_pose.pose.orientation = grasp_pose.pose.orientation

        lift_pose = PoseStamped()
        lift_pose.header.frame_id = self._motion_frame
        lift_pose.pose.position.x = point[0]
        lift_pose.pose.position.y = point[1]
        lift_pose.pose.position.z = point[2] + self.grasp_offset_z + self.lift_distance_z
        lift_pose.pose.orientation = grasp_pose.pose.orientation

        place_hover_pose = PoseStamped()
        place_hover_pose.header.frame_id = self._motion_frame
        place_hover_pose.pose.position.x = point[0] + self.place_translation[0]
        place_hover_pose.pose.position.y = point[1] + self.place_translation[1]
        place_hover_pose.pose.position.z = point[2] + self.grasp_offset_z + self.lift_distance_z + self.place_translation[2]
        place_hover_pose.pose.orientation = grasp_pose.pose.orientation

        self.get_logger().info(
            "Planned real-robot click pick-place: "
            f"clicked=({point[0]:.3f}, {point[1]:.3f}, {point[2]:.3f}), "
            f"hover=({hover_pose.pose.position.x:.3f}, {hover_pose.pose.position.y:.3f}, {hover_pose.pose.position.z:.3f}), "
            f"grasp=({grasp_pose.pose.position.x:.3f}, {grasp_pose.pose.position.y:.3f}, {grasp_pose.pose.position.z:.3f}), "
            f"place=({place_hover_pose.pose.position.x:.3f}, {place_hover_pose.pose.position.y:.3f}, {place_hover_pose.pose.position.z:.3f})"
        )
        if not self.execute_motion:
            self.get_logger().warn(
                "execute_motion is false; dry-run plan logged without moving. "
                "Set execute_motion:=true to run the pick-place sequence."
            )
            return False

        # Open gripper
        if not self._send_gripper_goal(
            position=self.gripper_open_position, max_effort=100.0
        ):
            return False

        # Move to hover
        if not self._compute_and_execute_cartesian_path(hover_pose):
            self.get_logger().error("Failed to move to hover pose")
            return False

        # Move to grasp
        if not self._compute_and_execute_cartesian_path(grasp_pose):
            self.get_logger().error("Failed to move to grasp pose")
            return False

        # Close gripper
        if not self._send_pick_gripper_close(max_effort=100.0):
            return False

        # Lift
        if not self._compute_and_execute_cartesian_path(lift_pose):
            self.get_logger().error("Failed to move to lift pose")
            return False

        # Move to place
        if not self._compute_and_execute_cartesian_path(place_hover_pose):
            self.get_logger().error("Failed to move to place pose")
            return False

        # Open gripper
        if not self._send_gripper_goal(
            position=self.gripper_open_position, max_effort=100.0
        ):
            return False

        # Return to the initial pose so the next clicked point starts from a known state.
        if not self.move_to_initial_pose():
            self.get_logger().error("Failed to return to initial pose after place")
            return False

        self.get_logger().info("Pick-place cycle completed; waiting for next clicked point")
        return True


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor()
    try:
        node = RealClickPickPlace()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.close_gripper_backend()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
