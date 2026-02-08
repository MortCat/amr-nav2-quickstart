#!/usr/bin/env python3
from __future__ import annotations

import time
from typing import List

import rclpy
from rclpy.client import Client
from rclpy.duration import Duration
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState, GetState
from lifecycle_msgs.msg import Transition, State
from tf2_ros import Buffer, TransformListener


class Nav2Activator(Node):
    """Configure and activate Nav2 lifecycle nodes."""

    def __init__(self) -> None:
        super().__init__('nav2_activator')

        self.declare_parameter(
            'node_names',
            [
                'controller_server',
                'smoother_server',
                'planner_server',
                'route_server',
                'behavior_server',
                'velocity_smoother',
                'collision_monitor',
                'bt_navigator',
                'waypoint_follower',
                'docking_server',
            ],
        )
        self.declare_parameter('startup_delay_sec', 2.0)
        self.declare_parameter('wait_timeout_sec', 12.0)
        self.declare_parameter('wait_for_publishers', ['/odometry/filtered', '/laser_scan'])
        self.declare_parameter('wait_for_tf', True)
        self.declare_parameter('tf_source_frame', 'odom')
        self.declare_parameter('tf_target_frame', 'base_link')
        self.declare_parameter('activation_retries', 3)
        self.declare_parameter('retry_delay_sec', 2.0)
        self.declare_parameter('timeout_sec', 8.0)

        self._nodes: List[str] = list(self.get_parameter('node_names').get_parameter_value().string_array_value)
        self._startup_delay = self.get_parameter('startup_delay_sec').get_parameter_value().double_value
        self._wait_timeout = self.get_parameter('wait_timeout_sec').get_parameter_value().double_value
        self._wait_topics: List[str] = list(self.get_parameter('wait_for_publishers').get_parameter_value().string_array_value)
        self._wait_for_tf = self.get_parameter('wait_for_tf').get_parameter_value().bool_value
        self._tf_source = self.get_parameter('tf_source_frame').get_parameter_value().string_value
        self._tf_target = self.get_parameter('tf_target_frame').get_parameter_value().string_value
        self._activation_retries = self.get_parameter('activation_retries').get_parameter_value().integer_value
        self._retry_delay = self.get_parameter('retry_delay_sec').get_parameter_value().double_value
        self._timeout = self.get_parameter('timeout_sec').get_parameter_value().double_value
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=False)

    def _wait_for_service(self, client: Client) -> bool:
        end = time.monotonic() + self._timeout
        while rclpy.ok():
            remaining = end - time.monotonic()
            if remaining <= 0.0:
                return False
            if client.wait_for_service(timeout_sec=min(0.5, remaining)):
                return True
        return False

    def _wait_for_publishers(self) -> None:
        if not self._wait_topics:
            return
        self.get_logger().info(f'Waiting for publishers: {self._wait_topics}')
        end = time.time() + self._wait_timeout
        remaining = set(self._wait_topics)
        while time.time() < end and remaining:
            rclpy.spin_once(self, timeout_sec=0.1)
            for topic in list(remaining):
                if self.count_publishers(topic) > 0:
                    remaining.remove(topic)
            if remaining:
                time.sleep(0.1)
        if remaining:
            self.get_logger().warn(f'Publishers not ready (timeout): {sorted(remaining)}')
        else:
            self.get_logger().info('All required publishers are available.')

    def _wait_for_transform(self) -> None:
        if not self._wait_for_tf:
            return
        self.get_logger().info(
            f'Waiting for TF: {self._tf_source} -> {self._tf_target}'
        )
        end = time.time() + self._wait_timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._tf_buffer.can_transform(
                self._tf_target,
                self._tf_source,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1),
            ):
                self.get_logger().info('Required TF is available.')
                return
            time.sleep(0.1)
        self.get_logger().warn('TF not available before timeout.')

    def _get_state(self, node_name: str) -> int | None:
        client = self.create_client(GetState, f'/{node_name}/get_state')
        if not self._wait_for_service(client):
            self.get_logger().warn(f'[{node_name}] get_state service not available.')
            return None
        req = GetState.Request()
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=self._timeout)
        if fut.result() is None:
            self.get_logger().warn(f'[{node_name}] get_state failed.')
            return None
        return fut.result().current_state.id

    def _change_state(self, node_name: str, transition_id: int) -> bool:
        client = self.create_client(ChangeState, f'/{node_name}/change_state')
        if not self._wait_for_service(client):
            self.get_logger().warn(f'[{node_name}] change_state service not available.')
            return False
        req = ChangeState.Request()
        req.transition.id = transition_id
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=self._timeout)
        return bool(fut.result() and fut.result().success)

    def run(self) -> None:
        time.sleep(self._startup_delay)
        self._wait_for_publishers()
        self._wait_for_transform()

        for name in self._nodes:
            for attempt in range(1, self._activation_retries + 1):
                state = self._get_state(name)
                if state is None:
                    break

                if state == State.PRIMARY_STATE_ACTIVE:
                    self.get_logger().info(f'[{name}] already active')
                    break

                if state == State.PRIMARY_STATE_UNCONFIGURED:
                    self.get_logger().info(f'[{name}] configuring...')
                    if not self._change_state(name, Transition.TRANSITION_CONFIGURE):
                        self.get_logger().error(f'[{name}] configure failed')
                    state = self._get_state(name)

                if state == State.PRIMARY_STATE_INACTIVE:
                    self.get_logger().info(f'[{name}] activating...')
                    if not self._change_state(name, Transition.TRANSITION_ACTIVATE):
                        self.get_logger().error(f'[{name}] activate failed')
                    state = self._get_state(name)

                if state == State.PRIMARY_STATE_ACTIVE:
                    self.get_logger().info(f'[{name}] active')
                    break

                if attempt < self._activation_retries:
                    self.get_logger().warn(
                        f'[{name}] not active yet, retrying in {self._retry_delay:.1f}s'
                    )
                    time.sleep(self._retry_delay)


def main() -> None:
    rclpy.init()
    node = Nav2Activator()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
