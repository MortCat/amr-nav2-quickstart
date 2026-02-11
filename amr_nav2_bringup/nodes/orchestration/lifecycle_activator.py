#!/usr/bin/env python3
from __future__ import annotations

import sys
import time
from pathlib import Path
from typing import Dict, List

import rclpy
from rclpy.client import Client
from rclpy.duration import Duration
from rclpy.node import Node
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from tf2_ros import Buffer, TransformListener


DEFAULT_NAV2_NODES = [
    'controller_server',
    'smoother_server',
    'planner_server',
    'route_server',
    'behavior_server',
    'velocity_smoother',
    'collision_monitor',
    'bt_navigator',
    'waypoint_follower',
]
_EMPTY_STRING_ARRAY_SENTINEL = '__amr_nav2_bringup_empty_array__'


def _profile_defaults(executable_name: str) -> Dict[str, object]:
    if executable_name == 'slam_toolbox_activator':
        return {
            'node_name': '/slam_toolbox',
            'node_names': [],
            'startup_delay_sec': 0.0,
            'wait_timeout_sec': 10.0,
            'wait_for_publishers': [],
            'wait_for_tf': False,
            'tf_source_frame': 'odom',
            'tf_target_frame': 'base_link',
            'activation_retries': 1,
            'retry_delay_sec': 2.0,
            'timeout_sec': 10.0,
        }
    if executable_name == 'nav2_activator':
        return {
            'node_name': '',
            'node_names': DEFAULT_NAV2_NODES,
            'startup_delay_sec': 2.0,
            'wait_timeout_sec': 12.0,
            'wait_for_publishers': ['/odometry/filtered', '/laser_scan'],
            'wait_for_tf': True,
            'tf_source_frame': 'odom',
            'tf_target_frame': 'base_link',
            'activation_retries': 3,
            'retry_delay_sec': 2.0,
            'timeout_sec': 8.0,
        }
    return {
        'node_name': '',
        'node_names': [],
        'startup_delay_sec': 0.0,
        'wait_timeout_sec': 12.0,
        'wait_for_publishers': [],
        'wait_for_tf': False,
        'tf_source_frame': 'odom',
        'tf_target_frame': 'base_link',
        'activation_retries': 1,
        'retry_delay_sec': 2.0,
        'timeout_sec': 8.0,
    }


def _normalize_node_name(name: str) -> str:
    name = name.strip()
    if not name:
        return ''
    if name.startswith('/'):
        return name
    return f'/{name}'


class LifecycleActivator(Node):
    """Configure and activate one or more lifecycle nodes."""

    def __init__(self, executable_name: str) -> None:
        super().__init__('lifecycle_activator')
        defaults = _profile_defaults(executable_name)

        self.declare_parameter('node_name', defaults['node_name'])
        self._declare_string_array_parameter('node_names', defaults['node_names'])
        self.declare_parameter('startup_delay_sec', defaults['startup_delay_sec'])
        self.declare_parameter('wait_timeout_sec', defaults['wait_timeout_sec'])
        self._declare_string_array_parameter(
            'wait_for_publishers', defaults['wait_for_publishers']
        )
        self.declare_parameter('wait_for_tf', defaults['wait_for_tf'])
        self.declare_parameter('tf_source_frame', defaults['tf_source_frame'])
        self.declare_parameter('tf_target_frame', defaults['tf_target_frame'])
        self.declare_parameter('activation_retries', defaults['activation_retries'])
        self.declare_parameter('retry_delay_sec', defaults['retry_delay_sec'])
        self.declare_parameter('timeout_sec', defaults['timeout_sec'])

        raw_nodes = self._get_string_array_parameter('node_names')
        single_node = (
            self.get_parameter('node_name').get_parameter_value().string_value.strip()
        )
        if single_node:
            raw_nodes.append(single_node)

        normalized_nodes = [_normalize_node_name(name) for name in raw_nodes]
        self._nodes = [name for name in dict.fromkeys(normalized_nodes) if name]
        self._startup_delay = (
            self.get_parameter('startup_delay_sec').get_parameter_value().double_value
        )
        self._wait_timeout = (
            self.get_parameter('wait_timeout_sec').get_parameter_value().double_value
        )
        self._wait_topics = self._get_string_array_parameter('wait_for_publishers')
        self._wait_for_tf = (
            self.get_parameter('wait_for_tf').get_parameter_value().bool_value
        )
        self._tf_source = (
            self.get_parameter('tf_source_frame').get_parameter_value().string_value
        )
        self._tf_target = (
            self.get_parameter('tf_target_frame').get_parameter_value().string_value
        )
        self._activation_retries = (
            self.get_parameter('activation_retries')
            .get_parameter_value()
            .integer_value
        )
        self._retry_delay = (
            self.get_parameter('retry_delay_sec').get_parameter_value().double_value
        )
        self._timeout = self.get_parameter('timeout_sec').get_parameter_value().double_value
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=False)

        self.get_logger().info(f'Target lifecycle nodes: {self._nodes}')
        if not self._nodes:
            self.get_logger().warn(
                'No lifecycle nodes configured. Set node_name or node_names.'
            )

    def _declare_string_array_parameter(self, name: str, default_value: List[str]) -> None:
        if default_value:
            self.declare_parameter(name, default_value)
            return
        self.declare_parameter(name, [_EMPTY_STRING_ARRAY_SENTINEL])

    def _get_string_array_parameter(self, name: str) -> List[str]:
        values = list(
            self.get_parameter(name).get_parameter_value().string_array_value
        )
        return [value for value in values if value != _EMPTY_STRING_ARRAY_SENTINEL]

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
        self.get_logger().info(f'Waiting for TF: {self._tf_source} -> {self._tf_target}')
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
        client = self.create_client(GetState, f'{node_name}/get_state')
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
        client = self.create_client(ChangeState, f'{node_name}/change_state')
        if not self._wait_for_service(client):
            self.get_logger().warn(f'[{node_name}] change_state service not available.')
            return False
        req = ChangeState.Request()
        req.transition.id = transition_id
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=self._timeout)
        return bool(fut.result() and fut.result().success)

    def _activate_node(self, node_name: str) -> bool:
        for attempt in range(1, self._activation_retries + 1):
            state = self._get_state(node_name)
            if state is None:
                break

            if state == State.PRIMARY_STATE_ACTIVE:
                self.get_logger().info(f'[{node_name}] already active')
                return True

            if state == State.PRIMARY_STATE_UNCONFIGURED:
                self.get_logger().info(f'[{node_name}] configuring...')
                if not self._change_state(node_name, Transition.TRANSITION_CONFIGURE):
                    self.get_logger().error(f'[{node_name}] configure failed')
                state = self._get_state(node_name)

            if state == State.PRIMARY_STATE_INACTIVE:
                self.get_logger().info(f'[{node_name}] activating...')
                if not self._change_state(node_name, Transition.TRANSITION_ACTIVATE):
                    self.get_logger().error(f'[{node_name}] activate failed')
                state = self._get_state(node_name)

            if state == State.PRIMARY_STATE_ACTIVE:
                self.get_logger().info(f'[{node_name}] active')
                return True

            if attempt < self._activation_retries:
                self.get_logger().warn(
                    f'[{node_name}] not active yet, retrying in {self._retry_delay:.1f}s'
                )
                time.sleep(self._retry_delay)

        self.get_logger().error(f'[{node_name}] failed to reach ACTIVE state.')
        return False

    def run(self) -> None:
        if self._startup_delay > 0.0:
            time.sleep(self._startup_delay)
        self._wait_for_publishers()
        self._wait_for_transform()

        for node_name in self._nodes:
            self._activate_node(node_name)


def main() -> None:
    rclpy.init()
    executable_name = Path(sys.argv[0]).name
    node = LifecycleActivator(executable_name=executable_name)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
