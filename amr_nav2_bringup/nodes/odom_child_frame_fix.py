#!/usr/bin/env python3
from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class OdomChildFrameFix(Node):
    """Republish /odom with a fixed child_frame_id."""

    def __init__(self) -> None:
        super().__init__('odom_child_frame_fix')

        self.declare_parameter('input_topic', '/odom')
        self.declare_parameter('output_topic', '/odometry/filtered')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('child_frame_id', 'base_link')
        self.declare_parameter('publish_tf', True)

        self._input_topic = self.get_parameter('input_topic').get_parameter_value().string_value
        self._output_topic = self.get_parameter('output_topic').get_parameter_value().string_value
        self._frame_id = self.get_parameter('frame_id').value
        self._child_frame_id = self.get_parameter('child_frame_id').value
        self._publish_tf = bool(self.get_parameter('publish_tf').value)

        self._pub = self.create_publisher(Odometry, self._output_topic, 10)
        sensor_qos = QoSProfile(depth=10)
        sensor_qos.reliability = QoSReliabilityPolicy.RELIABLE
        sensor_qos.history = QoSHistoryPolicy.KEEP_LAST
        self._sub = self.create_subscription(Odometry, self._input_topic, self._on_odom, sensor_qos)
        self._tf_broadcaster = TransformBroadcaster(self)

        self.get_logger().info(
            f'[OdomChildFrameFix] {self._input_topic} -> {self._output_topic} '
            f'(frame_id={self._frame_id}, child_frame_id={self._child_frame_id}, '
            f'publish_tf={self._publish_tf})'
        )

    def _on_odom(self, msg: Odometry) -> None:
        msg.header.frame_id = self._frame_id
        msg.child_frame_id = self._child_frame_id
        self._pub.publish(msg)

        if not self._publish_tf:
            return

        tf_msg = TransformStamped()
        tf_msg.header.stamp = msg.header.stamp
        tf_msg.header.frame_id = self._frame_id
        tf_msg.child_frame_id = self._child_frame_id
        tf_msg.transform.translation.x = msg.pose.pose.position.x
        tf_msg.transform.translation.y = msg.pose.pose.position.y
        tf_msg.transform.translation.z = msg.pose.pose.position.z
        tf_msg.transform.rotation = msg.pose.pose.orientation
        self._tf_broadcaster.sendTransform(tf_msg)


def main() -> None:
    rclpy.init()
    node = OdomChildFrameFix()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
