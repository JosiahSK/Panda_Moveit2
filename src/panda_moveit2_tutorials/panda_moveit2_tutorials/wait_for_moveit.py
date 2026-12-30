#!/usr/bin/env python3
"""
Readiness waiter for Panda MoveIt 2 tutorials.

Waits until /joint_states, /move_action, and the active ros2_control controllers
(joint_state_broadcaster, panda_arm_controller, panda_hand_controller) are ready
before launching downstream tutorial nodes.
"""

import argparse
import sys
import time

from controller_manager_msgs.srv import ListControllers
from moveit_msgs.action import MoveGroup
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState


REQUIRED_CONTROLLERS = (
    "joint_state_broadcaster",
    "panda_arm_controller",
    "panda_hand_controller",
)


class MoveItReadinessWaiter(Node):
    """Wait until MoveIt action server, joint states, and controllers are active."""

    def __init__(self):
        super().__init__("wait_for_moveit")
        self._got_joint_state = False
        self._joint_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self._on_joint_state,
            10,
        )
        self._move_client = ActionClient(self, MoveGroup, "/move_action")
        self._ctrl_client = self.create_client(
            ListControllers,
            "/controller_manager/list_controllers",
        )

    def _on_joint_state(self, msg):
        if msg.name:
            self._got_joint_state = True

    def wait_until_ready(self, timeout_sec: float = 45.0) -> bool:
        """Poll MoveIt and controller readiness without an arbitrary blind sleep."""
        deadline = time.monotonic() + timeout_sec
        print("[WAIT] Waiting for MoveIt (/move_action), /joint_states, and Panda controllers...")

        last_status = ""
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)

            if not self._got_joint_state:
                last_status = "/joint_states has not published yet"
                continue

            if not self._move_client.server_is_ready():
                last_status = "/move_action server is not ready yet"
                continue

            if not self._ctrl_client.service_is_ready():
                last_status = "/controller_manager/list_controllers service is not ready yet"
                continue

            future = self._ctrl_client.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            resp = future.result() if future.done() else None
            if resp is None:
                last_status = "Failed reading active controllers from /controller_manager"
                continue

            states = {c.name: c.state for c in resp.controller}
            if all(states.get(name) == "active" for name in REQUIRED_CONTROLLERS):
                print(
                    "[READY] Controllers active "
                    f"({', '.join(REQUIRED_CONTROLLERS)}) and /move_action ready."
                )
                time.sleep(0.5)
                return True

            last_status = f"Controller states: {states}"

        print(f"[ERROR] Timed out after {timeout_sec:.1f}s waiting for MoveIt demo: {last_status}")
        print("[HINT] Ensure 'ros2 launch panda_moveit2_tutorials panda_demo.launch.py' is running.")
        return False


def main(args=None):
    parser = argparse.ArgumentParser(description="Wait for Panda MoveIt 2 controllers and move_group")
    parser.add_argument("--timeout", type=float, default=45.0, help="Readiness timeout in seconds")
    known, _ = parser.parse_known_args(sys.argv[1:] if args is None else args)

    rclpy.init(args=args)
    waiter = MoveItReadinessWaiter()
    try:
        ready = waiter.wait_until_ready(timeout_sec=known.timeout)
    finally:
        waiter.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    sys.exit(0 if ready else 1)


if __name__ == "__main__":
    main()
