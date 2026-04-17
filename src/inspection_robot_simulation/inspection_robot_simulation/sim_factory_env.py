#!/usr/bin/env python3
"""
sim_factory_env.py - 工厂环境可视化节点

发布工厂环境的墙壁和障碍物作为 MarkerArray 用于 RViz 可视化
"""

import math
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA


class FactoryEnvNode(Node):
    """发布工厂环境可视化标记"""

    def __init__(self):
        super().__init__('sim_factory_env')

        self.marker_pub = self.create_publisher(MarkerArray, '/factory_markers', 10)
        self.timer = self.create_timer(2.0, self._publish_markers)

        self.get_logger().info('工厂环境可视化节点已启动')

    def _publish_markers(self):
        """发布工厂环境标记"""
        markers = MarkerArray()
        marker_id = 0

        wall_color = ColorRGBA(r=0.5, g=0.5, b=0.5, a=1.0)

        walls = [
            # 外墙
            ((-5.0, -5.0), (10.0, -5.0)),
            ((10.0, -5.0), (10.0, 8.0)),
            ((10.0, 8.0), (-5.0, 8.0)),
            ((-5.0, 8.0), (-5.0, -5.0)),
            # 生产线 A
            ((-3.0, 5.0), (0.0, 5.0)),
            ((0.0, 5.0), (0.0, 3.0)),
            ((0.0, 3.0), (-3.0, 3.0)),
            ((-3.0, 3.0), (-3.0, 5.0)),
            # 生产线 B
            ((2.0, 6.0), (5.0, 6.0)),
            ((5.0, 6.0), (5.0, 4.0)),
            ((5.0, 4.0), (2.0, 4.0)),
            ((2.0, 4.0), (2.0, 6.0)),
            # 仓库
            ((5.0, 0.0), (8.0, 0.0)),
            ((8.0, 0.0), (8.0, -3.0)),
            ((8.0, -3.0), (5.0, -3.0)),
            ((5.0, -3.0), (5.0, 0.0)),
            # 质检台
            ((1.0, -1.0), (3.0, -1.0)),
            ((3.0, -1.0), (3.0, -3.0)),
            ((3.0, -3.0), (1.0, -3.0)),
            ((1.0, -3.0), (1.0, -1.0)),
            # 办公区
            ((-3.0, 0.0), (-1.0, 0.0)),
            ((-1.0, 0.0), (-1.0, -2.0)),
            ((-1.0, -2.0), (-3.0, -2.0)),
            ((-3.0, -2.0), (-3.0, 0.0)),
            # 设备柱
            ((1.5, 2.0), (2.0, 2.0)),
            ((2.0, 2.0), (2.0, 1.5)),
            ((2.0, 1.5), (1.5, 1.5)),
            ((1.5, 1.5), (1.5, 2.0)),
            # 传送带
            ((-1.0, 1.0), (1.0, 1.0)),
            ((1.0, 1.0), (1.0, 0.5)),
            ((1.0, 0.5), (-1.0, 0.5)),
            ((-1.0, 0.5), (-1.0, 1.0)),
        ]

        for (x1, y1), (x2, y2) in walls:
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'factory_walls'
            marker.id = marker_id
            marker_id += 1
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.1
            marker.color = wall_color
            marker.pose.orientation.w = 1.0

            from geometry_msgs.msg import Point
            marker.points.append(Point(x=x1, y=y1, z=0.0))
            marker.points.append(Point(x=x2, y=y2, z=0.0))

            markers.markers.append(marker)

        # 区域标签
        labels = [
            ('生产线A', -1.5, 4.0),
            ('生产线B', 3.5, 5.0),
            ('仓库区', 6.5, -1.5),
            ('质检台', 2.0, -2.0),
            ('办公区', -2.0, -1.0),
            ('传送带', 0.0, 0.75),
        ]

        for text, x, y in labels:
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'factory_labels'
            marker.id = marker_id
            marker_id += 1
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.ADD
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 1.0
            marker.pose.orientation.w = 1.0
            marker.scale.z = 0.5
            marker.color = ColorRGBA(r=0.8, g=0.8, b=0.8, a=1.0)
            marker.text = text
            markers.markers.append(marker)

        self.marker_pub.publish(markers)
        self.timer.cancel()  # 只发布一次


def main(args=None):
    rclpy.init(args=args)
    node = FactoryEnvNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
