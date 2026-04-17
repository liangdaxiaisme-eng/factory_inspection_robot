#!/usr/bin/env python3
"""
sim_robot.py - 工厂巡检机器人主仿真节点

功能:
  7. 仿真硬件数据模拟功能
     - 模拟激光雷达 /scan 数据
     - 模拟里程计 /odom 数据
     - 模拟机器人底盘运动 /cmd_vel
     - 完全软件仿真，无需实体硬件

  8. 系统模块化与通信功能
     - 基于 ROS2 节点通信
     - 话题、服务机制实现数据交互

发布话题:
  /scan         (sensor_msgs/LaserScan)   - 模拟激光雷达
  /odom         (nav_msgs/Odometry)       - 模拟里程计
  /cmd_vel      (geometry_msgs/Twist)     - 接收速度指令

发布 TF:
  odom -> base_link
"""

import math
import random
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster


def quaternion_from_yaw(yaw: float) -> Quaternion:
    """从偏航角生成四元数"""
    q = Quaternion()
    q.w = math.cos(yaw / 2.0)
    q.z = math.sin(yaw / 2.0)
    q.x = 0.0
    q.y = 0.0
    return q


class FactoryEnvironment:
    """
    工厂环境定义 - 定义墙壁和障碍物用于激光雷达仿真

    使用线段表示墙壁和障碍物边界，激光射线与线段求交
    来模拟激光雷达数据。
    """

    def __init__(self):
        self.walls = []
        self._build_factory()

    def _build_factory(self):
        """构建工厂环境 - 包含外墙和内部结构"""
        # ========== 外墙 ==========
        self.walls.extend([
            ((-5.0, -5.0), (10.0, -5.0)),   # 下墙
            ((10.0, -5.0), (10.0, 8.0)),     # 右墙
            ((10.0, 8.0), (-5.0, 8.0)),      # 上墙
            ((-5.0, 8.0), (-5.0, -5.0)),     # 左墙
        ])

        # ========== 内部设备区 ==========
        # 生产线 A (左上区域)
        self.walls.extend([
            ((-3.0, 5.0), (0.0, 5.0)),
            ((0.0, 5.0), (0.0, 3.0)),
            ((0.0, 3.0), (-3.0, 3.0)),
            ((-3.0, 3.0), (-3.0, 5.0)),
        ])

        # 生产线 B (中上区域)
        self.walls.extend([
            ((2.0, 6.0), (5.0, 6.0)),
            ((5.0, 6.0), (5.0, 4.0)),
            ((5.0, 4.0), (2.0, 4.0)),
            ((2.0, 4.0), (2.0, 6.0)),
        ])

        # 仓库区 (右下区域)
        self.walls.extend([
            ((5.0, 0.0), (8.0, 0.0)),
            ((8.0, 0.0), (8.0, -3.0)),
            ((8.0, -3.0), (5.0, -3.0)),
            ((5.0, -3.0), (5.0, 0.0)),
        ])

        # 质检台 (中下区域)
        self.walls.extend([
            ((1.0, -1.0), (3.0, -1.0)),
            ((3.0, -1.0), (3.0, -3.0)),
            ((3.0, -3.0), (1.0, -3.0)),
            ((1.0, -3.0), (1.0, -1.0)),
        ])

        # 办公区 (左下区域)
        self.walls.extend([
            ((-3.0, 0.0), (-1.0, 0.0)),
            ((-1.0, 0.0), (-1.0, -2.0)),
            ((-1.0, -2.0), (-3.0, -2.0)),
            ((-3.0, -2.0), (-3.0, 0.0)),
        ])

        # 设备柱 (中区域)
        self.walls.extend([
            ((1.5, 2.0), (2.0, 2.0)),
            ((2.0, 2.0), (2.0, 1.5)),
            ((2.0, 1.5), (1.5, 1.5)),
            ((1.5, 1.5), (1.5, 2.0)),
        ])

        # 传送带区
        self.walls.extend([
            ((-1.0, 1.0), (1.0, 1.0)),
            ((1.0, 1.0), (1.0, 0.5)),
            ((1.0, 0.5), (-1.0, 0.5)),
            ((-1.0, 0.5), (-1.0, 1.0)),
        ])

    def ray_intersect(self, ox, oy, angle, max_range):
        """
        计算从 (ox, oy) 沿 angle 方向的射线与所有墙壁的最近交点

        返回: 距离 (如果没有交点则返回 max_range)
        """
        dx = math.cos(angle)
        dy = math.sin(angle)
        min_dist = max_range

        for (x1, y1), (x2, y2) in self.walls:
            dist = self._line_ray_intersect(ox, oy, dx, dy, x1, y1, x2, y2)
            if dist is not None and dist < min_dist:
                min_dist = dist

        return min_dist

    @staticmethod
    def _line_ray_intersect(ox, oy, dx, dy, x1, y1, x2, y2):
        """射线与线段求交"""
        vx = x2 - x1
        vy = y2 - y1

        denom = vx * dy - vy * dx
        if abs(denom) < 1e-10:
            return None

        t = ((x1 - ox) * dy - (y1 - oy) * dx) / denom
        u = ((x1 - ox) * vy - (y1 - oy) * vx) / denom

        if t >= 0 and t <= 1 and u >= 0:
            return u
        return None


class SimRobotNode(Node):
    """
    工厂巡检机器人仿真节点

    集成激光雷达仿真、里程计仿真、差速驱动运动学
    """

    def __init__(self):
        super().__init__('sim_robot')

        # ========== 参数声明 ==========
        self.declare_parameter('scan_range_max', 12.0)
        self.declare_parameter('scan_range_min', 0.12)
        self.declare_parameter('scan_num_readings', 360)
        self.declare_parameter('scan_frequency', 10.0)
        self.declare_parameter('noise_stddev', 0.02)
        self.declare_parameter('wheel_separation', 0.4)
        self.declare_parameter('wheel_radius', 0.065)
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 1.0)

        # ========== 获取参数 ==========
        self.scan_max = self.get_parameter('scan_range_max').value
        self.scan_min = self.get_parameter('scan_range_min').value
        self.num_readings = self.get_parameter('scan_num_readings').value
        self.scan_freq = self.get_parameter('scan_frequency').value
        self.noise_stddev = self.get_parameter('noise_stddev').value
        self.wheel_sep = self.get_parameter('wheel_separation').value
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.max_lin_vel = self.get_parameter('max_linear_vel').value
        self.max_ang_vel = self.get_parameter('max_angular_vel').value

        # ========== 机器人状态 ==========
        self.x = 0.0       # 位置 x
        self.y = 0.0       # 位置 y
        self.yaw = 0.0     # 航向角
        self.vx = 0.0      # 线速度
        self.vth = 0.0     # 角速度
        self.last_time = self.get_clock().now()

        # ========== 工厂环境 ==========
        self.env = FactoryEnvironment()

        # ========== QoS 配置 ==========
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        # ========== 发布者 ==========
        self.scan_pub = self.create_publisher(LaserScan, '/scan', sensor_qos)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        # ========== TF 广播器 ==========
        self.tf_broadcaster = TransformBroadcaster(self)

        # ========== 订阅者 ==========
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self._cmd_vel_callback, 10
        )

        # ========== 定时器 ==========
        scan_period = 1.0 / self.scan_freq
        self.scan_timer = self.create_timer(scan_period, self._publish_scan)
        self.odom_timer = self.create_timer(0.02, self._publish_odom)  # 50Hz

        self.get_logger().info(
            f'机器人仿真节点已启动\n'
            f'  环境: 工厂(含外墙+6个内部区域)\n'
            f'  激光雷达: {self.num_readings}束, 范围[{self.scan_min:.2f}, {self.scan_max:.1f}]m\n'
            f'  差速驱动: 轮距{self.wheel_sep}m, 轮半径{self.wheel_radius}m'
        )

    def _cmd_vel_callback(self, msg: Twist):
        """接收速度指令并限幅"""
        self.vx = max(-self.max_lin_vel, min(self.max_lin_vel, msg.linear.x))
        self.vth = max(-self.max_ang_vel, min(self.max_ang_vel, msg.angular.z))

    def _publish_odom(self):
        """发布里程计数据和 TF"""
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now

        if dt <= 0 or dt > 1.0:
            return

        # 更新位姿 (差速驱动运动学)
        self.x += self.vx * math.cos(self.yaw) * dt
        self.y += self.vx * math.sin(self.yaw) * dt
        self.yaw += self.vth * dt

        # 角度归一化
        while self.yaw > math.pi:
            self.yaw -= 2.0 * math.pi
        while self.yaw < -math.pi:
            self.yaw += 2.0 * math.pi

        # 发布 odom
        odom_msg = Odometry()
        odom_msg.header.stamp = now.to_msg()
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'

        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.pose.orientation = quaternion_from_yaw(self.yaw)

        odom_msg.twist.twist.linear.x = self.vx
        odom_msg.twist.twist.angular.z = self.vth

        # 协方差矩阵
        odom_msg.pose.covariance[0] = 0.01    # x
        odom_msg.pose.covariance[7] = 0.01    # y
        odom_msg.pose.covariance[35] = 0.03   # yaw
        odom_msg.twist.covariance[0] = 0.01
        odom_msg.twist.covariance[7] = 0.01
        odom_msg.twist.covariance[35] = 0.03

        self.odom_pub.publish(odom_msg)

        # 发布 TF: odom -> base_link
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = quaternion_from_yaw(self.yaw)
        self.tf_broadcaster.sendTransform(t)

    def _publish_scan(self):
        """发布模拟激光雷达数据"""
        now = self.get_clock().now()

        scan = LaserScan()
        scan.header.stamp = now.to_msg()
        scan.header.frame_id = 'lidar_link'

        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2.0 * math.pi / self.num_readings
        scan.time_increment = 0.0
        scan.scan_time = 1.0 / self.scan_freq
        scan.range_min = self.scan_min
        scan.range_max = self.scan_max

        ranges = []
        for i in range(self.num_readings):
            angle = scan.angle_min + i * scan.angle_increment
            # 在世界坐标中，激光雷达的位置
            lidar_x = self.x + 0.15 * math.cos(self.yaw)  # lidar 在 base_link 前方
            lidar_y = self.y + 0.15 * math.sin(self.yaw)
            world_angle = self.yaw + angle

            dist = self.env.ray_intersect(lidar_x, lidar_y, world_angle, self.scan_max)

            # 添加高斯噪声
            dist += random.gauss(0.0, self.noise_stddev)

            # 限制范围
            dist = max(self.scan_min, min(self.scan_max, dist))
            ranges.append(dist)

        scan.ranges = ranges
        scan.intensities = [100.0] * self.num_readings

        self.scan_pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = SimRobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
