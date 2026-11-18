#!/usr/bin/env python3
"""Visualize the latest cloth target; publishes markers only, never robot motion."""

import math

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from visualization_msgs.msg import Marker


class ClothTargetMarker(Node):
    def __init__(self):
        super().__init__('cloth_target_marker')
        self.publisher = self.create_publisher(Marker, '/cloth/target_marker', 10)
        self.create_subscription(PointStamped, '/cloth/grasp_target', self.on_target, 10)

    def on_target(self, msg):
        if not msg.header.frame_id or not all(
                math.isfinite(v) for v in (msg.point.x, msg.point.y, msg.point.z)):
            self.get_logger().warning('Ignoring invalid cloth target')
            return
        marker = Marker()
        marker.header = msg.header
        marker.ns = 'cloth_target'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position = msg.point
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.08
        marker.color.r = 1.0
        marker.color.g = 0.15
        marker.color.a = 1.0
        marker.lifetime = Duration(seconds=2.0).to_msg()
        self.publisher.publish(marker)


def main():
    rclpy.init()
    node = ClothTargetMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
