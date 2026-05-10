import rclpy
import time
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener
from common_interfaces_merlab.srv import SendJointTrajectoryPoint
from common_interfaces_merlab.srv import SendJointTrajectory
from common_interfaces_merlab.srv import SendPose
from trajectory_msgs.msg import JointTrajectoryPoint
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Pose
from geometry_msgs.msg import PointStamped


class SimpleTaskManager(rclpy.node.Node):
    def __init__(self):
        super().__init__("send_pose_test")
        self.declare_parameter("sample_point_topic", "/sample_point")
        self.declare_parameter("target_frame", "base_link")
        self.declare_parameter("grasp_approach_offset_z", 0.10)
        self.declare_parameter("lift_height", 0.15)
        self.declare_parameter("gripper_command_topic", "/forward_position_controller_gripper/commands")
        self.declare_parameter("gripper_closed_position", 0.695)
        self.declare_parameter("gripper_close_wait_sec", 2.0)
        self.latest_sample_point = None
        self.sample_point_topic = self.get_parameter("sample_point_topic").value
        self.target_frame = self.get_parameter("target_frame").value
        self.grasp_approach_offset_z = self.get_parameter("grasp_approach_offset_z").value
        self.lift_height = self.get_parameter("lift_height").value
        self.gripper_command_topic = self.get_parameter("gripper_command_topic").value
        self.gripper_closed_position = self.get_parameter("gripper_closed_position").value
        self.gripper_close_wait_sec = self.get_parameter("gripper_close_wait_sec").value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        sample_point_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.sample_point_sub = self.create_subscription(
            PointStamped,
            self.sample_point_topic,
            self.sample_point_callback,
            sample_point_qos,
        )
        self.gripper_command_pub = self.create_publisher(
            Float64MultiArray,
            self.gripper_command_topic,
            10,
        )

        self.cli_move_single_pose = self.create_client(SendJointTrajectoryPoint, 'move_traj_single_point')
        while not self.cli_move_single_pose.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')

        self.cli_move_multi_pose = self.create_client(SendJointTrajectory, 'move_traj_multi_point')
        while not self.cli_move_multi_pose.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')

        self.cli_cartersian_pose = self.create_client(SendPose, 'cartesian_ref')
        while not self.cli_cartersian_pose.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')

        self.get_logger().info('Service Active. Initiating')
        self.req_traj_multi_point = SendJointTrajectory.Request()
        self.req_traj_point = SendJointTrajectoryPoint.Request()
        self.req_pose_ref = SendPose.Request()
        self.get_logger().info(f'Waiting for sample points on {self.sample_point_topic}')
        self.get_logger().info(f'Publishing gripper commands on {self.gripper_command_topic}')

    def sample_point_callback(self, msg):
        self.latest_sample_point = msg
        self.get_logger().info(
            f'Received sample point in {msg.header.frame_id}: '
            f'x={msg.point.x:.3f}, y={msg.point.y:.3f}, z={msg.point.z:.3f}'
        )

    def sendTrajSinglePoint(self, goal_pose,time_from_start=4):
        self.req_traj_point.goal_point.positions = goal_pose
        self.req_traj_point.goal_point.time_from_start = Duration(sec=time_from_start,nanosec=0)
        return self.cli_move_single_pose.call_async(self.req_traj_point)
    
    def sendPose(self, goal_pose):
        self.req_pose_ref.pose = goal_pose
        return self.cli_cartersian_pose.call_async(self.req_pose_ref)

    def closeGripper(self):
        msg = Float64MultiArray()
        msg.data = [self.gripper_closed_position]
        self.gripper_command_pub.publish(msg)
        self.get_logger().info(
            f'Closing gripper: robotiq_finger_joint={self.gripper_closed_position:.3f}'
        )

    def sendTrajMultiPoint(self, traj_points,time_from_start=4):
        #self.req_traj_multi_point.goal_points.points = [[0.0,0.0,0.0,0.0,0.0,0.0],[0.0,0.0,0.0,0.0,0.0,0.0]]
        self.req_traj_multi_point.goal_points.points.clear()
        
        for x in range(len(traj_points)):
            one_point = JointTrajectoryPoint()
            one_point.positions = traj_points[x]
            one_point.time_from_start = Duration(sec=time_from_start[x],nanosec=0) 
            #one_point.positions = traj_points[x]
            self.req_traj_multi_point.goal_points.points.append(one_point)

        #for x in range(len(traj_points)):
        #    self.req_traj_multi_point.goal_points.points[x].positions = traj_points[x]
        #    self.req_traj_multi_point.goal_points.points[x].time_from_start = Duration(sec=time_from_start,nanosec=0)
        return self.cli_move_multi_pose.call_async(self.req_traj_multi_point)


def wait_for_success(node, future, label):
    rclpy.spin_until_future_complete(node, future)
    if not future.done():
        print(f'{label} did not finish')
        return False

    response = future.result()
    if response is None:
        print(f'{label} failed: no response')
        return False

    if response.success:
        print(f'{label} successful')
        return True

    print(f'{label} failed')
    return False


def wait_for_trajectory_execution(node, time_from_start, tolerance_sec=1.0):
    wait_sec = max(time_from_start) + tolerance_sec
    end_time = time.monotonic() + wait_sec
    while rclpy.ok() and time.monotonic() < end_time:
        rclpy.spin_once(node, timeout_sec=0.1)


def wait_for_sample_point(node, timeout_sec=30.0):
    end_time = time.monotonic() + timeout_sec
    while rclpy.ok() and node.latest_sample_point is None:
        if time.monotonic() >= end_time:
            return None
        rclpy.spin_once(node, timeout_sec=0.1)

    return node.latest_sample_point


def transform_sample_point(node, sample_point, timeout_sec=5.0):
    source_frame = sample_point.header.frame_id
    if not source_frame:
        node.get_logger().warn(
            f'Sample point has no frame_id; assuming it is already in {node.target_frame}'
        )
        return sample_point.point.x, sample_point.point.y, sample_point.point.z

    if source_frame == node.target_frame:
        return sample_point.point.x, sample_point.point.y, sample_point.point.z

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
                node.get_logger().warn(f'TF lookup failed: {exc}')
                return None

            return apply_transform(sample_point, transform)

        rclpy.spin_once(node, timeout_sec=0.1)

    node.get_logger().error(
        f'Could not transform sample point from {source_frame} to {node.target_frame}'
    )
    node.get_logger().error(f'Known TF frames:\n{node.tf_buffer.all_frames_as_string()}')
    return None


def apply_transform(point_stamped, transform_stamped):
    point = point_stamped.point
    transform = transform_stamped.transform
    rotated_x, rotated_y, rotated_z = rotate_vector(
        (point.x, point.y, point.z),
        (
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z,
            transform.rotation.w,
        ),
    )

    return (
        rotated_x + transform.translation.x,
        rotated_y + transform.translation.y,
        rotated_z + transform.translation.z,
    )


def rotate_vector(vector, quaternion):
    x, y, z = vector
    qx, qy, qz, qw = normalize_quaternion(quaternion)

    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r01 = 2.0 * (qx * qy - qz * qw)
    r02 = 2.0 * (qx * qz + qy * qw)
    r10 = 2.0 * (qx * qy + qz * qw)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
    r12 = 2.0 * (qy * qz - qx * qw)
    r20 = 2.0 * (qx * qz - qy * qw)
    r21 = 2.0 * (qy * qz + qx * qw)
    r22 = 1.0 - 2.0 * (qx * qx + qy * qy)

    return (
        r00 * x + r01 * y + r02 * z,
        r10 * x + r11 * y + r12 * z,
        r20 * x + r21 * y + r22 * z,
    )


def normalize_quaternion(quaternion):
    qx, qy, qz, qw = quaternion
    norm = (qx * qx + qy * qy + qz * qz + qw * qw) ** 0.5
    if norm == 0.0:
        return 0.0, 0.0, 0.0, 1.0

    return qx / norm, qy / norm, qz / norm, qw / norm


def set_top_down_gripper_orientation(pose):
    pose.orientation.x = 1.0
    pose.orientation.y = 0.0
    pose.orientation.z = 0.0
    pose.orientation.w = 0.0


def main():
    rclpy.init()

    task_manager = SimpleTaskManager()
    #future = task_manager.sendTrajSinglePoint([-1.64,-1.673,-2.98,-1.365,1.603,0.0],time_from_start=6)
    #future2 = task_manager.sendTrajMultiPoint([[0.0,0.0,0.0,0.0,0.0,0.0],[0.5,0.5,0.0,0.0,0.0,0.0],[0.0,0.0,0.0,0.0,0.0,0.0]],time_from_start=[3,6,9])
    #future2 = task_manager.sendTrajMultiPoint([[1.0,0.0,0.0,0.0,0.0,0.0],[0.0,0.0,0.0,0.0,0.0,0.0],[0.0,-0.5,0.0,0.0,0.0,0.0]],time_from_start=[3,6,9])
    w = Pose()
    w.position.x = -0.117
    w.position.y = 0.449
    w.position.z = 0.559
    set_top_down_gripper_orientation(w)
    trajectory_time_from_start = [3]
    future = task_manager.sendTrajMultiPoint([[-3.14, -1.67, -0.55, -1.39, 1.39, 0.0]], time_from_start=trajectory_time_from_start)
    if not wait_for_success(task_manager, future, 'Joint trajectory request'):
        task_manager.destroy_node()
        rclpy.shutdown()
        return

    wait_for_trajectory_execution(task_manager, trajectory_time_from_start)

    sample_point = wait_for_sample_point(task_manager)
    if sample_point is None:
        print('No sample point received. Click the camera image in get_object_pose first.')
        task_manager.destroy_node()
        rclpy.shutdown()
        return

    base_link_point = transform_sample_point(task_manager, sample_point)
    if base_link_point is None:
        task_manager.destroy_node()
        rclpy.shutdown()
        return

    w.position.x = base_link_point[0]
    w.position.y = base_link_point[1]
    w.position.z = base_link_point[2] + task_manager.grasp_approach_offset_z
    set_top_down_gripper_orientation(w)
    task_manager.get_logger().info(
        f'Target pose in {task_manager.target_frame}: '
        f'x={w.position.x:.3f}, y={w.position.y:.3f}, z={w.position.z:.3f}'
        f' (sample z={base_link_point[2]:.3f}, offset z={task_manager.grasp_approach_offset_z:.3f})'
    )

    future = task_manager.sendPose(w)
    if not wait_for_success(task_manager, future, 'Cartesian pose request'):
        task_manager.destroy_node()
        rclpy.shutdown()
        return

    task_manager.closeGripper()
    end_time = time.monotonic() + task_manager.gripper_close_wait_sec
    while rclpy.ok() and time.monotonic() < end_time:
        rclpy.spin_once(task_manager, timeout_sec=0.1)

    lift_pose = Pose()
    lift_pose.position.x = w.position.x
    lift_pose.position.y = w.position.y
    lift_pose.position.z = w.position.z + task_manager.lift_height
    lift_pose.orientation = w.orientation
    task_manager.get_logger().info(
        f'Lifting object to {task_manager.target_frame}: '
        f'x={lift_pose.position.x:.3f}, y={lift_pose.position.y:.3f}, z={lift_pose.position.z:.3f}'
    )

    future = task_manager.sendPose(lift_pose)
    wait_for_success(task_manager, future, 'Lift pose request')


    task_manager.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
