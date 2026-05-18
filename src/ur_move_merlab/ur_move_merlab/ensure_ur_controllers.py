import time

import rclpy
from rclpy.executors import ExternalShutdownException
from controller_manager_msgs.srv import ConfigureController
from controller_manager_msgs.srv import ListControllers
from controller_manager_msgs.srv import LoadController
from controller_manager_msgs.srv import SwitchController
from rclpy.duration import Duration
from rclpy.node import Node


class EnsureUrControllers(Node):
    def __init__(self):
        super().__init__("ensure_ur_controllers")
        self.declare_parameter(
            "controllers",
            ["joint_state_broadcaster", "joint_trajectory_controller"],
        )
        self.declare_parameter("controller_manager", "/controller_manager")
        self.declare_parameter("retry_period_sec", 2.0)
        self.declare_parameter("service_timeout_sec", 1.0)

        self.controllers = list(self.get_parameter("controllers").value)
        self.controller_manager = self.get_parameter("controller_manager").value
        self.retry_period_sec = float(self.get_parameter("retry_period_sec").value)
        self.service_timeout_sec = float(self.get_parameter("service_timeout_sec").value)

        self.list_client = self.create_client(
            ListControllers, f"{self.controller_manager}/list_controllers"
        )
        self.load_client = self.create_client(
            LoadController, f"{self.controller_manager}/load_controller"
        )
        self.configure_client = self.create_client(
            ConfigureController, f"{self.controller_manager}/configure_controller"
        )
        self.switch_client = self.create_client(
            SwitchController, f"{self.controller_manager}/switch_controller"
        )
        self.ensure_in_progress = False

        self.get_logger().info(
            f"Ensuring controllers stay active via {self.controller_manager}: "
            + ", ".join(self.controllers)
        )

    def call_service(self, client, request, timeout_sec=None):
        if timeout_sec is None:
            timeout_sec = self.service_timeout_sec
        if not client.wait_for_service(timeout_sec=timeout_sec):
            return None

        future = client.call_async(request)
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done():
            return None
        return future.result()

    def ensure_controllers(self):
        if self.ensure_in_progress:
            return

        self.ensure_in_progress = True
        try:
            self._ensure_controllers()
        finally:
            self.ensure_in_progress = False

    def _ensure_controllers(self):
        states = self.list_controller_states()
        if states is None:
            return

        missing = [name for name in self.controllers if name not in states]
        for name in missing:
            request = LoadController.Request()
            request.name = name
            load_response = self.call_service(self.load_client, request)
            if load_response is None or not load_response.ok:
                self.get_logger().warn(f"Controller {name} is not loaded yet")
                return
            self.get_logger().info(f"Loaded controller {name}")

        states = self.list_controller_states()
        if states is None:
            return

        unconfigured = [
            name for name in self.controllers if states.get(name) == "unconfigured"
        ]
        for name in unconfigured:
            request = ConfigureController.Request()
            request.name = name
            configure_response = self.call_service(
                self.configure_client, request, timeout_sec=max(5.0, self.service_timeout_sec)
            )
            if configure_response is None or not configure_response.ok:
                self.get_logger().warn(f"Controller {name} could not be configured")
                return
            self.get_logger().info(f"Configured controller {name}")

        states = self.list_controller_states()
        if states is None:
            return

        inactive = [
            name for name in self.controllers if states.get(name) == "inactive"
        ]
        active = [name for name in self.controllers if states.get(name) == "active"]
        not_ready = [
            name
            for name in self.controllers
            if states.get(name) not in ("active", "inactive")
        ]
        if not_ready:
            self.get_logger().warn(
                "Controllers are not ready for activation: "
                + ", ".join(f"{name}={states.get(name, 'missing')}" for name in not_ready)
            )
            return
        if len(active) == len(self.controllers):
            return

        request = SwitchController.Request()
        request.activate_controllers = inactive
        request.deactivate_controllers = []
        request.strictness = SwitchController.Request.BEST_EFFORT
        request.activate_asap = True
        request.timeout = Duration(seconds=5.0).to_msg()

        switch_response = self.call_service(
            self.switch_client, request, timeout_sec=max(5.0, self.service_timeout_sec)
        )
        if switch_response is None:
            self.get_logger().warn("Controller activation service call timed out")
            return
        if not switch_response.ok:
            self.get_logger().warn(
                "Controller activation failed: " + switch_response.message
            )
            return

        states = self.list_controller_states()
        if states is None:
            return
        still_inactive = [
            name for name in self.controllers if states.get(name) != "active"
        ]
        if still_inactive:
            self.get_logger().warn(
                "Controller activation requested, but not all controllers are active: "
                + ", ".join(f"{name}={states.get(name, 'missing')}" for name in still_inactive)
            )
            return

        self.get_logger().info("Active controllers: " + ", ".join(self.controllers))

    def list_controller_states(self):
        response = self.call_service(self.list_client, ListControllers.Request())
        if response is None:
            self.get_logger().warn(
                f"Controller manager {self.controller_manager} is not available yet"
            )
            return None
        return {controller.name: controller.state for controller in response.controller}


def main(args=None):
    rclpy.init(args=args)
    node = EnsureUrControllers()
    try:
        while rclpy.ok():
            node.ensure_controllers()
            end_time = time.monotonic() + node.retry_period_sec
            while rclpy.ok() and time.monotonic() < end_time:
                rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
