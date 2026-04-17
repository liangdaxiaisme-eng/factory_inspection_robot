#!/usr/bin/env python3
"""
status_monitor.py - 机器人状态监控节点 (功能点 6)

功能:
  - 实时显示机器人位置、速度、航向
  - 显示路径、障碍物、激光点云
  - 可视化地图与导航过程

发布话题:
  /robot_status     (std_msgs/String)    - 机器人状态汇总
  /status_markers   (visualization_msgs/MarkerArray) - 状态可视化标记
"""

import math
import json

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA


class StatusMonitor(Node):
    """
    机器人状态监控节点

    订阅各传感器和状态话题，汇总并发布状态信息
    """

    def __init__(self):
        super().__init__('status_monitor')

        # ========== 状态数据 ==========
        self.position = {'x': 0.0, 'y': 0.0, 'z': 0.0}
        self.orientation = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}
        self.yaw = 0.0
        self.linear_vel = 0.0
        self.angular_vel = 0.0
        self.scan_ranges = []
        self.scan_min = 0.0
        self.scan_max = 0.0
        self.global_path = None
        self.obstacle_count = 0

        # ========== 发布者 ==========
        self.status_pub = self.create_publisher(String, '/robot_status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/status_markers', 10)

        # ========== 订阅者 ==========
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_vel_cb, 10)
        self.create_subscription(Path, '/plan', self._global_path_cb, 10)

        # ========== 定时器 ==========
        self.status_timer = self.create_timer(0.5, self._publish_status)
        self.marker_timer = self.create_timer(1.0, self._publish_markers)

        self.get_logger().info(
            '状态监控节点已启动\n'
            '  监控话题: /odom, /scan, /cmd_vel, /plan\n'
            '  发布: /robot_status, /status_markers'
        )

    def _odom_cb(self, msg: Odometry):
        """里程计回调"""
        self.position['x'] = msg.pose.pose.position.x
        self.position['y'] = msg.pose.pose.position.y
        self.position['z'] = msg.pose.pose.position.z
        self.orientation = {
            'x': msg.pose.pose.orientation.x,
            'y': msg.pose.pose.orientation.y,
            'z': msg.pose.pose.orientation.z,
            'w': msg.pose.pose.orientation.w,
        }
        # 计算偏航角
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.linear_vel = msg.twist.twist.linear.x
        self.angular_vel = msg.twist.twist.angular.z

    def _scan_cb(self, msg: LaserScan):
        """激光雷达回调"""
        self.scan_ranges = msg.ranges if msg.ranges else []
        if self.scan_ranges:
            valid = [r for r in self.scan_ranges if msg.range_min < r < msg.range_max]
            if valid:
                self.scan_min = min(valid)
                self.scan_max = max(valid)
                self.obstacle_count = sum(1 for r in valid if r < 1.0)

    def _cmd_vel_cb(self, msg: Twist):
        """速度指令回调"""
        pass  # 速度已从 odom 获取

    def _global_path_cb(self, msg: Path):
        """全局路径回调"""
        self.global_path = msg

    def _publish_status(self):
        """发布机器人状态"""
        yaw_deg = math.degrees(self.yaw)

        # 计算罗盘方向
        compass = self._yaw_to_compass(self.yaw)

        status = {
            'timestamp': self.get_clock().now().nanoseconds / 1e9,
            'position': {
                'x': round(self.position['x'], 3),
                'y': round(self.position['y'], 3),
            },
            'heading': {
                'yaw_rad': round(self.yaw, 3),
                'yaw_deg': round(yaw_deg, 1),
                'compass': compass,
            },
            'velocity': {
                'linear': round(self.linear_vel, 3),
                'angular': round(self.angular_vel, 3),
            },
            'lidar': {
                'min_range': round(self.scan_min, 2),
                'max_range': round(self.scan_max, 2),
                'nearby_obstacles': self.obstacle_count,
            },
            'navigation': {
                'has_global_path': self.global_path is not None,
                'path_length': len(self.global_path.poses) if self.global_path else 0,
            },
        }

        msg = String()
        msg.data = json.dumps(status, ensure_ascii=False)
        self.status_pub.publish(msg)

    def _publish_markers(self):
        """发布状态可视化标记"""
        markers = MarkerArray()
        marker_id = 0

        # 机器人位置标记
        robot_marker = Marker()
        robot_marker.header.frame_id = 'map'
        robot_marker.header.stamp = self.get_clock().now().to_msg()
        robot_marker.ns = 'robot_status'
        robot_marker.id = marker_id
        marker_id += 1
        robot_marker.type = Marker.ARROW
        robot_marker.action = Marker.ADD
        robot_marker.pose.position.x = self.position['x']
        robot_marker.pose.position.y = self.position['y']
        robot_marker.pose.position.z = 0.5
        robot_marker.pose.orientation.x = self.orientation['x']
        robot_marker.pose.orientation.y = self.orientation['y']
        robot_marker.pose.orientation.z = self.orientation['z']
        robot_marker.pose.orientation.w = self.orientation['w']
        robot_marker.scale.x = 0.5
        robot_marker.scale.y = 0.1
        robot_marker.scale.z = 0.1
        robot_marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
        markers.markers.append(robot_marker)

        # 近距离障碍物标记
        if self.scan_ranges:
            angle = -math.pi
            increment = 2.0 * math.pi / len(self.scan_ranges)
            for r in self.scan_ranges:
                if 0.12 < r < 1.0:
                    ox = self.position['x'] + r * math.cos(self.yaw + angle)
                    oy = self.position['y'] + r * math.sin(self.yaw + angle)
                    m = Marker()
                    m.header.frame_id = 'map'
                    m.header.stamp = self.get_clock().now().to_msg()
                    m.ns = 'nearby_obstacles'
                    m.id = marker_id
                    marker_id += 1
                    m.type = Marker.SPHERE
                    m.action = Marker.ADD
                    m.pose.position.x = ox
                    m.pose.position.y = oy
                    m.pose.position.z = 0.1
                    m.pose.orientation.w = 1.0
                    m.scale.x = 0.1
                    m.scale.y = 0.1
                    m.scale.z = 0.1
                    m.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.6)
                    markers.markers.append(m)
                angle += increment

        # 速度指示
        vel_marker = Marker()
        vel_marker.header.frame_id = 'map'
        vel_marker.header.stamp = self.get_clock().now().to_msg()
        vel_marker.ns = 'velocity'
        vel_marker.id = marker_id
        marker_id += 1
        vel_marker.type = Marker.TEXT_VIEW_FACING
        vel_marker.action = Marker.ADD
        vel_marker.pose.position.x = self.position['x']
        vel_marker.pose.position.y = self.position['y']
        vel_marker.pose.position.z = 1.0
        vel_marker.pose.orientation.w = 1.0
        vel_marker.scale.z = 0.3
        vel_marker.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        vel_marker.text = (f'v={self.linear_vel:.2f}m/s\n'
                           f'ω={self.angular_vel:.2f}rad/s\n'
                           f'{self._yaw_to_compass(self.yaw)} {math.degrees(self.yaw):.0f}°')
        markers.markers.append(vel_marker)

        self.marker_pub.publish(markers)

    @staticmethod
    def _yaw_to_compass(yaw: float) -> str:
        """将偏航角转换为罗盘方向"""
        yaw_deg = math.degrees(yaw) % 360
        dirs = ['N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW']
        idx = round(yaw_deg / 45) % 8
        return dirs[idx]


def main(args=None):
    rclpy.init(args=args)
    node = StatusMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
