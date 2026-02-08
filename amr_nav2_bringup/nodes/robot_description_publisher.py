#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


DEFAULT_URDF = """<?xml version="1.0"?>
<robot name="amr_fallback">
  <link name="base_link">
    <visual>
      <origin xyz="0 0 0.15" rpy="0 0 0"/>
      <geometry>
        <box size="0.6 0.45 0.3"/>
      </geometry>
      <material name="body_color">
        <color rgba="0.2 0.6 0.9 1.0"/>
      </material>
    </visual>
  </link>
</robot>
"""


class RobotDescriptionPublisher(Node):
    """Publish URDF XML on a topic for RViz RobotModel."""

    def __init__(self) -> None:
        super().__init__('robot_description_publisher')

        self.declare_parameter('description_topic', '/robot_description')
        self.declare_parameter('robot_description_file', '')
        self.declare_parameter('publish_period_sec', 2.0)

        self._topic = str(self.get_parameter('description_topic').value)
        self._description_file = str(self.get_parameter('robot_description_file').value).strip()
        self._period_sec = self.get_parameter('publish_period_sec').get_parameter_value().double_value

        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        qos.reliability = ReliabilityPolicy.RELIABLE

        self._pub = self.create_publisher(String, self._topic, qos)
        self._msg = String()
        self._msg.data = self._load_urdf()

        self._pub.publish(self._msg)
        self.create_timer(max(0.1, self._period_sec), self._republish)

        self.get_logger().info(
            f'[RobotDescriptionPublisher] publishing {len(self._msg.data)} chars to {self._topic}'
        )

    def _load_urdf(self) -> str:
        if not self._description_file:
            self.get_logger().warn('robot_description_file is empty. Using fallback URDF.')
            return DEFAULT_URDF

        path = Path(self._description_file)
        if not path.is_file():
            self.get_logger().error(
                f'URDF file not found: {self._description_file}. Using fallback URDF.'
            )
            return DEFAULT_URDF

        try:
            data = path.read_text(encoding='utf-8').strip()
        except Exception as exc:
            self.get_logger().error(
                f'Failed to read URDF file: {self._description_file} ({exc}). Using fallback URDF.'
            )
            return DEFAULT_URDF

        if not data:
            self.get_logger().error(
                f'URDF file is empty: {self._description_file}. Using fallback URDF.'
            )
            return DEFAULT_URDF

        return data

    def _republish(self) -> None:
        self._pub.publish(self._msg)


def main() -> None:
    rclpy.init()
    node = RobotDescriptionPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
