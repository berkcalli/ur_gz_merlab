#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.duration import Duration


class URTestNode(Node):
    def __init__(self):
        super().__init__("ur_test_node")

        self.get_logger().info("UR Test Node started")

        self.joint_state_topics = [
            "/joint_states",
            "joint_states",
            "/joint_state",
            "joint_state",
        ]
        self.joint_state_subs = []
        for topic in self.joint_state_topics:
            self.joint_state_subs.append(
                self.create_subscription(
                    JointState,
                    topic,
                    self.joint_state_callback,
                    10,
                )
            )

        self.controller_manager_client = self.create_client(ListControllers, "/controller_manager/list_controllers")
        self.switch_controller_client = self.create_client(SwitchController, "/controller_manager/switch_controller")
        self.trajectory_client = None
        self.controller_name = None
        self.controller_ready = False
        self.controller_requesting = False
        self.controller_future = None
        self.activation_future = None
        self.current_joint_state = None
        self.command_sent = False
        self.joint_state_wait_count = 0
        self.controller_wait_count = 0

        self.get_logger().info("Waiting for /controller_manager/list_controllers service...")
        if not self.controller_manager_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error("Controller manager service not available!")
            return
        self.get_logger().info("Controller manager service is available!")

        self.get_logger().info("Waiting for /controller_manager/switch_controller service...")
        if not self.switch_controller_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error("Switch controller service not available!")
            return
        self.get_logger().info("Switch controller service is available!")

        self.status_timer = self.create_timer(1.0, self.on_status_timer)

    def joint_state_callback(self, msg):
        if self.current_joint_state is None:
            self.get_logger().info(f"Received first joint state from topic: positions={list(msg.position)}")
        self.current_joint_state = msg

    def on_status_timer(self):
        if self.command_sent:
            return

        if not self.controller_ready:
            if not self.controller_requesting:
                self.request_controller_list()
            self.controller_wait_count += 1
            self.get_logger().info(f"Waiting for active trajectory controller... ({self.controller_wait_count}s)")
            if self.controller_wait_count >= 15 and not self.controller_ready:
                self.log_controller_diagnostics()
                self.command_sent = True
                self.status_timer.cancel()
            return

        if self.current_joint_state is None:
            self.joint_state_wait_count += 1
            self.get_logger().info(f"Waiting for joint states... ({self.joint_state_wait_count}s)")
            if self.joint_state_wait_count >= 10:
                self.log_joint_state_diagnostics()
                self.command_sent = True
                self.status_timer.cancel()
            return

        self.get_logger().info("Received joint state, sending test trajectory")
        self.test_simple_motion()
        self.command_sent = True
        self.status_timer.cancel()

    def request_controller_list(self):
        self.controller_requesting = True
        req = ListControllers.Request()
        self.controller_future = self.controller_manager_client.call_async(req)
        self.controller_future.add_done_callback(self.controller_list_callback)

    def controller_list_callback(self, future):
        self.controller_requesting = False
        if future.cancelled():
            self.get_logger().warn("Controller list request was cancelled")
            return
        if future.exception() is not None:
            self.get_logger().warn(f"Controller list service exception: {future.exception()}")
            return

        response = future.result()
        if response is None:
            self.get_logger().warn("Failed to call list_controllers service")
            return

        controllers = response.controller
        if not controllers:
            self.get_logger().warn("No controllers reported by controller manager")
            return

        self.get_logger().debug(
            "ListControllers response: "
            + ", ".join(f"{c.name}({c.type},{c.state})" for c in controllers)
        )

        active_joint_controller = next(
            (c for c in controllers if c.name == "joint_trajectory_controller" and c.state == "active"),
            None,
        )
        if active_joint_controller is not None:
            self.prepare_trajectory_client(active_joint_controller.name)
            return

        joint_controller = next(
            (c for c in controllers if c.name == "joint_trajectory_controller"),
            None,
        )
        if joint_controller is not None:
            self.get_logger().warn(
                "Found joint_trajectory_controller but it is not active: "
                f"{joint_controller.name}({joint_controller.state})"
            )
            self.activate_controller(joint_controller.name)
            return

        self.get_logger().warn("joint_trajectory_controller is not available in controller manager")

    def log_controller_diagnostics(self):
        topic_names = [name for name, _ in self.get_topic_names_and_types()]
        controllers = []
        if self.controller_future is not None and self.controller_future.done():
            try:
                controllers = self.controller_future.result().controller
            except Exception:
                controllers = []
        self.get_logger().error("Controller selection failed after timeout.")
        self.get_logger().error(f"Available topics: {topic_names}")
        self.get_logger().error(
            "Controllers: "
            + ", ".join(f"{c.name}({c.type},{c.state})" for c in controllers)
        )
        self.get_logger().error("Make sure the correct trajectory controller is loaded and active.")

    def pick_preferred_controller(self, controllers):
        if not controllers:
            return None

        exact_joint = [c for c in controllers if c.name == "joint_trajectory_controller"]
        if exact_joint:
            return exact_joint[0].name

        return None

    def activate_controller(self, controller_name: str):
        if self.activation_future is not None and not self.activation_future.done():
            return

        req = SwitchController.Request()
        req.activate_controllers = [controller_name]
        req.deactivate_controllers = []
        req.strictness = SwitchController.Request.BEST_EFFORT
        req.activate_asap = False
        req.timeout = Duration(seconds=5.0).to_msg()

        self.get_logger().info(f"Activating controller {controller_name}...")
        self.activation_future = self.switch_controller_client.call_async(req)
        self.activation_future.add_done_callback(
            lambda future: self.activation_callback(future, controller_name)
        )

    def activation_callback(self, future, controller_name: str):
        if future.cancelled():
            self.get_logger().warn("Controller activation request was cancelled")
            return
        if future.exception() is not None:
            self.get_logger().warn(f"Controller activation service exception: {future.exception()}")
            return

        response = future.result()
        if response is None or not response.ok:
            message = response.message if response is not None else "no response"
            self.get_logger().warn(
                f"Failed to activate controller {controller_name}: {message}"
            )
            return

        self.get_logger().info(f"Controller {controller_name} activated successfully")
        self.prepare_trajectory_client(controller_name)

    def prepare_trajectory_client(self, controller_name: str):
        self.controller_name = controller_name
        self.trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            f"/{self.controller_name}/follow_joint_trajectory",
        )
        if self.trajectory_client.wait_for_server(timeout_sec=5.0):
            self.controller_ready = True
            self.get_logger().info(f"Controller {self.controller_name} is ready")
        else:
            self.get_logger().warn(
                f"Action server /{self.controller_name}/follow_joint_trajectory not available yet"
            )
            self.controller_name = None

    def log_joint_state_diagnostics(self):
        topic_names = [name for name, _ in self.get_topic_names_and_types()]
        self.get_logger().error("No joint state messages received yet.")
        self.get_logger().error(f"Subscribed joint topics: {self.joint_state_topics}")
        self.get_logger().error(f"Available topics: {topic_names}")
        self.get_logger().error("Confirm the UR driver is publishing joint states.")

    def test_simple_motion(self):
        if self.current_joint_state is None:
            self.get_logger().error("No joint states received yet!")
            return

        self.get_logger().info("=" * 50)
        self.get_logger().info("Testing UR Robot Motion")
        self.get_logger().info("=" * 50)

        trajectory = JointTrajectory()
        trajectory.joint_names = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
        ]

        joint_position_map = dict(zip(self.current_joint_state.name, self.current_joint_state.position))
        try:
            current_positions = [joint_position_map[name] for name in trajectory.joint_names]
        except KeyError as exc:
            self.get_logger().error(
                f"Current joint state is missing expected joint '{exc.args[0]}'. "
                f"Available names: {self.current_joint_state.name}"
            )
            return

        self.get_logger().info(f"Current joint positions: {[f'{p:.3f}' for p in current_positions]}")

        point1 = JointTrajectoryPoint()
        point1.positions = current_positions
        point1.velocities = [0.0] * len(current_positions)
        point1.time_from_start = Duration(seconds=0).to_msg()

        target_positions = current_positions.copy()
        target_positions[0] += 0.3
        point2 = JointTrajectoryPoint()
        point2.positions = target_positions
        point2.velocities = [0.0] * 6
        point2.time_from_start = Duration(seconds=2.0).to_msg()

        trajectory.points = [point1, point2]

        self.get_logger().info(f"Target joint positions: {[f'{p:.3f}' for p in target_positions]}")
        self.get_logger().info("Sending trajectory...")

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory

        self.send_goal_future = self.trajectory_client.send_goal_async(goal)
        self.send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected!")
            return

        self.get_logger().info("Goal accepted! Waiting for result...")
        self.result_future = goal_handle.get_result_async()
        self.result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result()
        self.get_logger().info("=" * 50)
        self.get_logger().info("Trajectory execution completed!")
        if self.current_joint_state is not None:
            final_positions = list(self.current_joint_state.position)
            self.get_logger().info(f"Final joint positions: {[f'{p:.3f}' for p in final_positions]}")
        self.get_logger().info("=" * 50)


def main(args=None):
    rclpy.init(args=args)
    node = URTestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
