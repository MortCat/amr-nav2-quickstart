#!/usr/bin/env python3
from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState, GetState
from lifecycle_msgs.msg import Transition


class SlamToolboxActivator(Node):
    """Configure and activate the slam_toolbox lifecycle node."""

    def __init__(self) -> None:
        super().__init__('slam_toolbox_activator')

        self.declare_parameter('node_name', '/slam_toolbox')
        self.declare_parameter('timeout_sec', 10.0)

        self._node_name = self.get_parameter('node_name').value
        self._timeout = self.get_parameter('timeout_sec').get_parameter_value().double_value

        self._change_state = self.create_client(
            ChangeState, f'{self._node_name}/change_state'
        )
        self._get_state = self.create_client(
            GetState, f'{self._node_name}/get_state'
        )

        self.get_logger().info(f'[SlamToolboxActivator] target={self._node_name}')

    def _wait_for_services(self) -> bool:
        end = time.time() + self._timeout
        while time.time() < end:
            if self._change_state.wait_for_service(timeout_sec=0.5) and \
               self._get_state.wait_for_service(timeout_sec=0.5):
                return True
        return False

    def _get_current_state(self) -> int | None:
        req = GetState.Request()
        future = self._get_state.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self._timeout)
        if future.result() is None:
            return None
        return future.result().current_state.id

    def _change(self, transition_id: int) -> bool:
        req = ChangeState.Request()
        req.transition.id = transition_id
        future = self._change_state.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self._timeout)
        return bool(future.result() and future.result().success)

    def run(self) -> None:
        if not self._wait_for_services():
            self.get_logger().error('slam_toolbox lifecycle services not available.')
            return

        state = self._get_current_state()
        if state is None:
            self.get_logger().error('Failed to get slam_toolbox state.')
            return

        # Configure
        if state == 1:  # UNCONFIGURED
            self.get_logger().info('Configuring slam_toolbox...')
            if not self._change(Transition.TRANSITION_CONFIGURE):
                self.get_logger().error('Configure failed.')
                return
            state = self._get_current_state()

        # Activate
        if state == 2:  # INACTIVE
            self.get_logger().info('Activating slam_toolbox...')
            if not self._change(Transition.TRANSITION_ACTIVATE):
                self.get_logger().error('Activate failed.')
                return

        self.get_logger().info('slam_toolbox is active.')


def main() -> None:
    rclpy.init()
    node = SlamToolboxActivator()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
