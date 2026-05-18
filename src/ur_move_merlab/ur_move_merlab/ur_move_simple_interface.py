#!/usr/bin/env python3
# Copyright (c) 2024 FZI Forschungszentrum Informatik
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the {copyright_holder} nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

#
# Author: Felix Exner

# This is an example of how to interface the robot without any additional ROS components. For
# real-life applications, we do recommend to use something like MoveIt!

import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from builtin_interfaces.msg import Duration
from action_msgs.msg import GoalStatus
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from common_interfaces_merlab.srv import SendJointTrajectory
from common_interfaces_merlab.srv import SendJointTrajectoryPoint
from common_interfaces_merlab.srv import SendPose

from geometry_msgs.msg import Pose
from tf2_ros import Buffer, TransformListener
from rclpy.duration import Duration as RclpyDuration
from moveit_msgs.srv import GetCartesianPath
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import RobotState, MoveItErrorCodes
from sensor_msgs.msg import JointState


class JTCClient(rclpy.node.Node):

    def __init__(self):
        super().__init__("jtc_client")
        self._cb_group = ReentrantCallbackGroup()
        self.declare_parameter("controller_name", "joint_trajectory_controller")
        self.declare_parameter("joint_trajectory_timeout_sec", 90.0)
        self.declare_parameter(
            "joints",
            [
                "shoulder_pan_joint",
                "shoulder_lift_joint",
                "elbow_joint",
                "wrist_1_joint",
                "wrist_2_joint",
                "wrist_3_joint",
            ],
        )

        self.controller_name = self.get_parameter("controller_name").value
        self.joint_trajectory_timeout_sec = float(
            self.get_parameter("joint_trajectory_timeout_sec").value
        )
        controller_name = self.controller_name + "/follow_joint_trajectory"
        self.joints = self.get_parameter("joints").value

        if self.joints is None or len(self.joints) == 0:
            raise Exception('"joints" parameter is required')

        self._action_client = ActionClient(
            self, FollowJointTrajectory, controller_name, callback_group=self._cb_group
        )
        self.get_logger().debug(f"Waiting for action server on {controller_name}")
        self._action_client.wait_for_server()
        self.get_logger().debug(f"Action server is detected")

        self.srv_single_point_traj = self.create_service(
            SendJointTrajectoryPoint,
            'move_traj_single_point',
            self.singlePointTrajectoryCallback,
            callback_group=self._cb_group,
        )
        self.srv_multi_point_traj = self.create_service(
            SendJointTrajectory,
            'move_traj_multi_point',
            self.multiPointTrajectoryCallback,
            callback_group=self._cb_group,
        )
        self.srv_pose = self.create_service(
            SendPose,
            'cartesian_ref',
            self.trajectoryExecutionCallback,
            callback_group=self._cb_group,
        )

        self.i = 0
        self._last_joint_state = None
        self._joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self._joint_state_cb, 10, callback_group=self._cb_group
        )
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # For MoveIt Cartesian Path execution
        self.compute_client = self.create_client(
            GetCartesianPath, "/compute_cartesian_path", callback_group=self._cb_group
        )
        self.execute_action = ActionClient(
            self, ExecuteTrajectory, "/execute_trajectory", callback_group=self._cb_group
        )
        self.get_logger().debug("Waiting for /compute_cartesian_path...")
        self.compute_client.wait_for_service()
        self.get_logger().debug("/compute_cartesian_path service is available. Resuming...")
        self.get_logger().debug("Waiting for /execute_trajectory action...")
        self.execute_action.wait_for_server()
        self.get_logger().debug("/execute_trajectory action server is available. Resuming...")

    def _joint_state_cb(self, msg):
        if msg.name:
            self._last_joint_state = msg

    def trajectoryExecutionCallback(self, request, response):
        self.get_logger().info("Received Cartesian Path service")
        if self._last_joint_state is None:
            self.get_logger().error("No /joint_states received yet; cannot compute Cartesian path.")
            response.success = False
            response.message = "No /joint_states received yet."
            return response
        
        req = GetCartesianPath.Request()

        # Required fields
        req.group_name = "ur_manipulator"
        req.max_step = 0.01
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        req.max_velocity_scaling_factor = 1.0
        req.max_acceleration_scaling_factor = 1.0

        # Optional: set start state (empty means current state)
        req.start_state = RobotState()
        req.start_state.joint_state = self._last_joint_state

        # Define waypoints relative to current tool0 pose to avoid unreachable targets.
        try:
            tf = self._tf_buffer.lookup_transform(
                "base_link", "tool0", rclpy.time.Time(), timeout=RclpyDuration(seconds=1.0)
            )
        except Exception as exc:
            self.get_logger().error(f"TF lookup failed: {exc}")
            response.success = False
            response.message = "TF lookup failed for base_link->tool0."
            return response
        self.get_logger().debug("Current tool0 pose obtained via TF.")
        w1 = Pose()
        w1.position.x = tf.transform.translation.x
        w1.position.y = tf.transform.translation.y
        w1.position.z = tf.transform.translation.z
        w1.orientation = tf.transform.rotation

        w2 = request.pose

        req.waypoints = [w1, w2]

        # If needed, set planning frame explicitly
        req.link_name = "tool0"  # tip link
        req.header.frame_id = "base_link"

        future = self.compute_client.call_async(req)
        self.get_logger().debug("Waiting for Cartesian path computation...")
        start = time.monotonic()
        while rclpy.ok() and not future.done():
            if time.monotonic() - start > 10.0:
                self.get_logger().error("Cartesian path service call timed out")
                response.success = False
                return response
            time.sleep(0.05)
        self.get_logger().debug("Cartesian path computation finished.")
        res = future.result()

        if res is None:
            self.get_logger().error("Cartesian path service call failed")
            response.success = False
            return response

        self.get_logger().debug(f"Cartesian path fraction: {res.fraction}")

        if res.fraction < 0.9:
            self.get_logger().warn("Low path fraction, not executing")
            response.success = False
            return response

        exec_goal = ExecuteTrajectory.Goal()
        exec_goal.trajectory = res.solution
        exec_goal.controller_names = [self.controller_name]

        self.get_logger().debug("Sending ExecuteTrajectory goal")
        exec_future = self.execute_action.send_goal_async(exec_goal)
        start = time.monotonic()
        while rclpy.ok() and not exec_future.done():
            if time.monotonic() - start > 5.0:
                self.get_logger().error("ExecuteTrajectory goal send timed out")
                response.success = False
                return response
            time.sleep(0.05)
        goal_handle = exec_future.result()

        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error("Execute trajectory action rejected")
            response.success = False
            return response

        self.get_logger().debug("ExecuteTrajectory goal accepted, waiting for result")
        result_future = goal_handle.get_result_async()
        start = time.monotonic()
        while rclpy.ok() and not result_future.done():
            if time.monotonic() - start > 30.0:
                self.get_logger().error("ExecuteTrajectory action timed out")
                response.success = False
                return response
            time.sleep(0.05)
        result = result_future.result()
        if result is None:
            self.get_logger().error("Execute trajectory action failed")
            response.success = False
        else:
            error_code = result.result.error_code.val
            if error_code != MoveItErrorCodes.SUCCESS:
                self.get_logger().error(
                    f"ExecuteTrajectory failed, MoveIt error code: {error_code}"
                )
                response.success = False
            else:
                self.get_logger().info("Execution requested")
                response.success = True

        return response


    def singlePointTrajectoryCallback(self, request, response):

        self.get_logger().info("Received Single Pose service")
        response.success = self.execute_setpoint(request.goal_point)
        return response

    def multiPointTrajectoryCallback(self, request, response):

        self.get_logger().info("Received Trajectory with multiple set points")
        response.success = self.execute_multi_point_trajectory(request.goal_points)
        return response
    


    def execute_setpoint(self, trajectory_point):
        self.get_logger().info(f"Executing one setpoint")
        goal = JointTrajectory()
        goal.joint_names = self.joints
        point = JointTrajectoryPoint()
        point = trajectory_point
 
        goal.points.append(point)

        goal_to_execute = FollowJointTrajectory.Goal()
        goal_to_execute.trajectory = goal

        goal_to_execute.goal_time_tolerance = Duration(sec=0, nanosec=500000000)
        goal_to_execute.goal_tolerance = [
            JointTolerance(position=0.01, velocity=0.01, name=self.joints[i]) for i in range(6)
        ]

        return self.send_joint_trajectory_goal(goal_to_execute)
        

    def execute_multi_point_trajectory(self, trajectory_points):
        self.get_logger().info("Executing multiple setpoint")
        goal = JointTrajectory()
        goal.joint_names = self.joints
        if not trajectory_points.points:
            self.get_logger().error("Received empty joint trajectory")
            return False

        for point_x in trajectory_points.points:
            print('Point positions:', point_x.positions)
            print('Point time_from_start:', point_x.time_from_start)

            goal.points.append(point_x)

        goal_to_execute = FollowJointTrajectory.Goal()
        goal_to_execute.trajectory = goal

        goal_to_execute.goal_time_tolerance = Duration(sec=0, nanosec=500000000)
        goal_to_execute.goal_tolerance = [
            JointTolerance(position=0.02, velocity=0.02, name=self.joints[i]) for i in range(6)
        ]

        return self.send_joint_trajectory_goal(goal_to_execute)

    def send_joint_trajectory_goal(self, goal_to_execute, timeout_sec=None):
        if timeout_sec is None:
            timeout_sec = self.joint_trajectory_timeout_sec

        send_goal_future = self._action_client.send_goal_async(goal_to_execute)
        start = time.monotonic()
        while rclpy.ok() and not send_goal_future.done():
            if time.monotonic() - start > 5.0:
                self.get_logger().error("Joint trajectory goal send timed out")
                return False
            time.sleep(0.05)

        goal_handle = send_goal_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Joint trajectory goal rejected")
            return False

        result_future = goal_handle.get_result_async()
        start = time.monotonic()
        while rclpy.ok() and not result_future.done():
            if time.monotonic() - start > timeout_sec:
                self.get_logger().error("Joint trajectory execution timed out")
                return False
            time.sleep(0.05)

        result = result_future.result()
        if result is None:
            self.get_logger().error("Joint trajectory returned no result")
            return False

        status = result.status
        error_code = result.result.error_code
        self.get_logger().info(f"Done with result: {self.status_to_str(status)}")
        if status != GoalStatus.STATUS_SUCCEEDED:
            return False
        if error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(
                f"Joint trajectory failed: {self.error_code_to_str(error_code)}"
            )
            return False
        return True
        
    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected :(")
            raise RuntimeError("Goal rejected :(")

        self.get_logger().debug("Goal accepted :)")

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        status = future.result().status
        self.get_logger().info(f"Done with result: {self.status_to_str(status)}")

    @staticmethod
    def error_code_to_str(error_code):
        if error_code == FollowJointTrajectory.Result.SUCCESSFUL:
            return "SUCCESSFUL"
        if error_code == FollowJointTrajectory.Result.INVALID_GOAL:
            return "INVALID_GOAL"
        if error_code == FollowJointTrajectory.Result.INVALID_JOINTS:
            return "INVALID_JOINTS"
        if error_code == FollowJointTrajectory.Result.OLD_HEADER_TIMESTAMP:
            return "OLD_HEADER_TIMESTAMP"
        if error_code == FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED:
            return "PATH_TOLERANCE_VIOLATED"
        if error_code == FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED:
            return "GOAL_TOLERANCE_VIOLATED"

    @staticmethod
    def status_to_str(error_code):
        if error_code == GoalStatus.STATUS_UNKNOWN:
            return "UNKNOWN"
        if error_code == GoalStatus.STATUS_ACCEPTED:
            return "ACCEPTED"
        if error_code == GoalStatus.STATUS_EXECUTING:
            return "EXECUTING"
        if error_code == GoalStatus.STATUS_CANCELING:
            return "CANCELING"
        if error_code == GoalStatus.STATUS_SUCCEEDED:
            return "SUCCEEDED"
        if error_code == GoalStatus.STATUS_CANCELED:
            return "CANCELED"
        if error_code == GoalStatus.STATUS_ABORTED:
            return "ABORTED"

def main(args=None):
    rclpy.init(args=args)

    jtc_client = JTCClient()
    try:
        executor = MultiThreadedExecutor()
        executor.add_node(jtc_client)
        executor.spin()
    except RuntimeError as err:
        jtc_client.get_logger().error(str(err))
    except SystemExit:
        rclpy.logging.get_logger("jtc_client").info("Done")

    rclpy.shutdown()

if __name__ == "__main__":
       main()
