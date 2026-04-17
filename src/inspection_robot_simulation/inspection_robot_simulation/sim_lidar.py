#!/usr/bin/env python3
"""
sim_lidar.py - 独立激光雷达仿真节点 (功能点 7)

订阅: /tf (获取 base_link 位置)
发布: /scan (sensor_msgs/LaserScan)
"""

import math
import random
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped


class SimLidarNode(Node):
    """独立激光雷达仿真 - 用于测试或无完整仿真时"""

    def __init__(self):
        super().__init__('sim_lidar')
        self.get_logger().info('激光雷达仿真节点已启动 (使用 sim_robot 集成节点代替)')


def main(args=None):
    rclpy.init(args=args)
    node = SimLidarNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
