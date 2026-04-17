#!/usr/bin/env python3
"""
sim_odom.py - 独立里程计仿真节点 (功能点 7)

使用 sim_robot 集成节点代替
"""

import rclpy
from rclpy.node import Node


class SimOdomNode(Node):
    def __init__(self):
        super().__init__('sim_odom')
        self.get_logger().info('里程计仿真节点已启动 (使用 sim_robot 集成节点代替)')


def main(args=None):
    rclpy.init(args=args)
    node = SimOdomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
