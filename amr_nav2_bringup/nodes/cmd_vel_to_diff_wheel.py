#!/usr/bin/env python3
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


class CmdVelToDiffWheel(Node):
    """Convert Twist cmd_vel to diff wheel commands (Float64MultiArray)."""

    def __init__(self) -> None:
        super().__init__('cmd_vel_to_diff_wheel')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('diff_wheel_topic', '/diff_wheel_cmd')
        self.declare_parameter('wheel_separation_m', 0.55)
        self.declare_parameter('wheel_radius_m', 0.12)
        self.declare_parameter('output_unit', 'deg')

        self._cmd_vel_topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        self._diff_wheel_topic = self.get_parameter('diff_wheel_topic').get_parameter_value().string_value
        self._wheel_separation = self.get_parameter('wheel_separation_m').get_parameter_value().double_value
        self._wheel_radius = self.get_parameter('wheel_radius_m').get_parameter_value().double_value
        self._output_unit = self.get_parameter('output_unit').get_parameter_value().string_value.lower()
        self._invalid_params_logged = False

        self._pub = self.create_publisher(Float64MultiArray, self._diff_wheel_topic, 10)
        self._sub = self.create_subscription(Twist, self._cmd_vel_topic, self._on_cmd_vel, 10)

        self.get_logger().info(
            f'[CmdVelToDiffWheel] {self._cmd_vel_topic} -> {self._diff_wheel_topic} '
            f'(wheel_separation_m={self._wheel_separation:.3f}, '
            f'wheel_radius_m={self._wheel_radius:.3f}, '
            f'unit={self._output_unit})'
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        if self._wheel_separation <= 0.0 or self._wheel_radius <= 0.0:
            if not self._invalid_params_logged:
                self.get_logger().error('wheel_separation_m and wheel_radius_m must be > 0.')
                self._invalid_params_logged = True
            return

        v = msg.linear.x
        omega = msg.angular.z

        wl = (v - (omega * self._wheel_separation / 2.0)) / self._wheel_radius
        wr = (v + (omega * self._wheel_separation / 2.0)) / self._wheel_radius

        if self._output_unit in ('deg', 'degree', 'degrees'):
            wl = math.degrees(wl)
            wr = math.degrees(wr)

        out = Float64MultiArray()
        out.data = [wl, wr]
        self._pub.publish(out)


def main() -> None:
    rclpy.init()
    node = CmdVelToDiffWheel()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
