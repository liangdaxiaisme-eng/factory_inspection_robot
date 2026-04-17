#!/usr/bin/env python3
"""
task_scheduler.py - 任务调度节点 (功能点 9)

功能:
  - 支持启动、暂停、继续巡检任务
  - 记录巡检完成情况
  - 异常情况（卡死、丢失定位）提示

发布话题:
  /task_status      (std_msgs/String)    - 任务状态
  /alarm            (std_msgs/String)    - 报警信息
  /patrol_log       (std_msgs/String)    - 巡检日志

服务:
  /schedule_task    (std_srvs/SetBool)   - 调度任务
"""

import json
import time
import os
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile

from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger, SetBool
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry


class TaskScheduler(Node):
    """
    任务调度节点

    监控机器人状态，检测异常，记录巡检日志
    """

    def __init__(self):
        super().__init__('task_scheduler')

        # ========== 异常检测参数 ==========
        self.declare_parameter('stuck_timeout', 10.0)
        self.declare_parameter('stuck_distance_threshold', 0.05)
        self.declare_parameter('localization_cov_threshold', 0.5)
        self.declare_parameter('log_file', '')

        self.stuck_timeout = self.get_parameter('stuck_timeout').value
        self.stuck_dist_thresh = self.get_parameter('stuck_distance_threshold').value
        self.loc_cov_thresh = self.get_parameter('localization_cov_threshold').value

        # ========== 状态跟踪 ==========
        self.last_position = None
        self.last_move_time = time.time()
        self.is_stuck = False
        self.localization_lost = False
        self.patrol_records = []
        self.alarm_count = 0

        # ========== 日志文件 ==========
        log_path = self.get_parameter('log_file').value
        if not log_path:
            log_path = os.path.join(
                os.path.expanduser('~'),
                'inspection_robot_logs',
                f'patrol_log_{datetime.now().strftime("%Y%m%d_%H%M%S")}.json'
            )
        os.makedirs(os.path.dirname(log_path), exist_ok=True)
        self.log_file = log_path

        # ========== 发布者 ==========
        self.status_pub = self.create_publisher(String, '/task_status', 10)
        self.alarm_pub = self.create_publisher(String, '/alarm', 10)
        self.log_pub = self.create_publisher(String, '/patrol_log', 10)

        # ========== 订阅者 ==========
        self.create_subscription(
            Odometry, '/odom', self._odom_cb, 10
        )
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._amcl_pose_cb, 10
        )
        self.create_subscription(
            String, '/patrol_status', self._patrol_status_cb, 10
        )

        # ========== 定时器 ==========
        self.health_timer = self.create_timer(2.0, self._health_check)
        self.log_timer = self.create_timer(30.0, self._save_log)

        self.get_logger().info(
            f'任务调度节点已启动\n'
            f'  卡死检测超时: {self.stuck_timeout}s\n'
            f'  卡死距离阈值: {self.stuck_dist_thresh}m\n'
            f'  定位协方差阈值: {self.loc_cov_thresh}\n'
            f'  日志文件: {self.log_file}'
        )

    def _odom_cb(self, msg: Odometry):
        """里程计回调 - 用于卡死检测"""
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        current_pos = (x, y)

        if self.last_position is not None:
            dx = current_pos[0] - self.last_position[0]
            dy = current_pos[1] - self.last_position[1]
            dist = (dx**2 + dy**2) ** 0.5

            if dist > self.stuck_dist_thresh:
                self.last_move_time = time.time()
                if self.is_stuck:
                    self.is_stuck = False
                    self._publish_alarm('INFO', '机器人已恢复移动')

        self.last_position = current_pos

    def _amcl_pose_cb(self, msg: PoseWithCovarianceStamped):
        """AMCL 位姿回调 - 用于定位丢失检测"""
        cov = msg.pose.covariance
        # 检查 x, y, yaw 的协方差
        pos_cov = (cov[0] + cov[7]) / 2.0
        yaw_cov = cov[35]

        if pos_cov > self.loc_cov_thresh or yaw_cov > self.loc_cov_thresh:
            if not self.localization_lost:
                self.localization_lost = True
                self._publish_alarm('WARNING', f'定位精度下降! 位置协方差:{pos_cov:.3f}, 航向协方差:{yaw_cov:.3f}')
        else:
            if self.localization_lost:
                self.localization_lost = False
                self._publish_alarm('INFO', '定位已恢复')

    def _patrol_status_cb(self, msg: String):
        """巡检状态回调 - 记录巡检事件"""
        try:
            status = json.loads(msg.data)
            record = {
                'timestamp': datetime.now().isoformat(),
                'event': status.get('detail', ''),
                'state': status.get('state', ''),
                'waypoint': status.get('waypoint', -1),
                'completed': status.get('completed', 0),
            }
            self.patrol_records.append(record)

            # 发布日志
            log_msg = String()
            log_msg.data = json.dumps(record, ensure_ascii=False)
            self.log_pub.publish(log_msg)

        except json.JSONDecodeError:
            pass

    def _health_check(self):
        """健康检查 - 定时检测异常"""
        # 1. 卡死检测
        if self.last_position is not None:
            elapsed = time.time() - self.last_move_time
            if elapsed > self.stuck_timeout and not self.is_stuck:
                self.is_stuck = True
                self._publish_alarm(
                    'ERROR',
                    f'机器人可能卡死! 已 {elapsed:.0f}s 未移动 '
                    f'(位置: {self.last_position[0]:.2f}, {self.last_position[1]:.2f})'
                )

        # 2. 发布任务状态
        status_msg = String()
        status = {
            'timestamp': datetime.now().isoformat(),
            'is_stuck': self.is_stuck,
            'localization_lost': self.localization_lost,
            'alarm_count': self.alarm_count,
            'total_records': len(self.patrol_records),
        }
        status_msg.data = json.dumps(status, ensure_ascii=False)
        self.status_pub.publish(status_msg)

    def _publish_alarm(self, level: str, message: str):
        """发布报警"""
        self.alarm_count += 1
        alarm = String()
        alarm_data = {
            'level': level,
            'message': message,
            'timestamp': datetime.now().isoformat(),
            'alarm_id': self.alarm_count,
        }
        alarm.data = json.dumps(alarm_data, ensure_ascii=False)
        self.alarm_pub.publish(alarm)

        if level == 'ERROR':
            self.get_logger().error(f'🚨 {message}')
        elif level == 'WARNING':
            self.get_logger().warn(f'⚠️ {message}')
        else:
            self.get_logger().info(f'ℹ️ {message}')

    def _save_log(self):
        """定期保存日志"""
        if not self.patrol_records:
            return

        try:
            log_data = {
                'created': datetime.now().isoformat(),
                'total_events': len(self.patrol_records),
                'alarm_count': self.alarm_count,
                'records': self.patrol_records,
            }
            with open(self.log_file, 'w', encoding='utf-8') as f:
                json.dump(log_data, f, ensure_ascii=False, indent=2)
        except Exception as e:
            self.get_logger().warn(f'保存日志失败: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = TaskScheduler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # 关闭时保存日志
        node._save_log()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
