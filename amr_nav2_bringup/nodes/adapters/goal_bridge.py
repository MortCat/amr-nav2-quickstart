#!/usr/bin/env python3
from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


class GoalBridge(Node):
    """Subscribe PoseStamped goals and forward them to Nav2 NavigateToPose action."""

    def __init__(self) -> None:
        super().__init__('goal_bridge')

        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('navigate_action', '/navigate_to_pose')

        self._goal_topic = self.get_parameter('goal_topic').get_parameter_value().string_value
        self._action_name = self.get_parameter('navigate_action').get_parameter_value().string_value

        self._action_client = ActionClient(self, NavigateToPose, self._action_name)
        self._sub = self.create_subscription(PoseStamped, self._goal_topic, self._on_goal, 10)

        self.get_logger().info(f'[GoalBridge] {self._goal_topic} -> {self._action_name}')

    def _on_goal(self, msg: PoseStamped) -> None:
        if not self._action_client.wait_for_server(timeout_sec=0.5):
            self.get_logger().warn('NavigateToPose action server not available yet.')
            return

        goal = NavigateToPose.Goal()
        goal.pose = msg

        self.get_logger().info(
            f'[GoalBridge] Goal: frame={msg.header.frame_id} '
            f'x={msg.pose.position.x:.3f}, y={msg.pose.position.y:.3f}'
        )

        fut = self._action_client.send_goal_async(goal)
        fut.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('[GoalBridge] Goal rejected')
            return
        self.get_logger().info('[GoalBridge] Goal accepted')
        res_fut = handle.get_result_async()
        res_fut.add_done_callback(self._on_result)

    def _on_result(self, future):
        try:
            _ = future.result().result
            self.get_logger().info('[GoalBridge] Goal finished')
        except Exception as ex:
            self.get_logger().error(f'[GoalBridge] Result error: {ex}')


def main() -> None:
    rclpy.init()
    node = GoalBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
