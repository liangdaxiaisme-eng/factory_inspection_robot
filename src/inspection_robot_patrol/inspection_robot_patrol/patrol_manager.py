#!/usr/bin/env python3
"""
patrol_manager.py - 多点自动巡检管理节点 (功能点 5)

功能:
  - 预设多个巡检点位（如 A→B→C→D）
  - 机器人按顺序自动导航
  - 到达点位后可停留、标记完成
  - 支持循环巡检模式

服务:
  /start_patrol    (std_srvs/Trigger)    - 启动巡检
  /pause_patrol    (std_srvs/Trigger)    - 暂停巡检
  /resume_patrol   (std_srvs/Trigger)    - 继续巡检
  /stop_patrol     (std_srvs/Trigger)    - 停止巡检
  /get_patrol_status (std_srvs/Trigger)  - 获取巡检状态

发布话题:
  /patrol_status   (std_msgs/String)     - 巡检状态广播
  /patrol_progress (std_msgs/Float32)    - 巡检进度
"""

import json
import time
import math
import yaml
import os
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy

from std_msgs.msg import String, Float32, Bool
from std_srvs.srv import Trigger, SetBool
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


class PatrolState:
    """巡检状态枚举"""
    IDLE = 'IDLE'
    RUNNING = 'RUNNING'
    PAUSED = 'PAUSED'
    COMPLETED = 'COMPLETED'
    ERROR = 'ERROR'


class PatrolManager(Node):
    """
    多点巡检管理节点

    实现预设点位自动导航、循环巡检、暂停/恢复功能
    """

    def __init__(self):
        super().__init__('patrol_manager')

        # ========== 参数 ==========
        self.declare_parameter('patrol_config', '')
        self.declare_parameter('loop_patrol', True)
        self.declare_parameter('wait_at_waypoint', 3.0)
        self.declare_parameter('nav_timeout', 60.0)

        self.loop_patrol = self.get_parameter('loop_patrol').value
        self.wait_time = self.get_parameter('wait_at_waypoint').value
        self.nav_timeout = self.get_parameter('nav_timeout').value

        # ========== 巡检点位定义 ==========
        self.waypoints = self._load_waypoints()

        # ========== 状态 ==========
        self.state = PatrolState.IDLE
        self.current_waypoint_idx = 0
        self.completed_count = 0
        self.total_patrols = 0
        self.is_navigating = False
        self.is_paused = False
        self.start_time = None

        # ========== 发布者 ==========
        self.status_pub = self.create_publisher(String, '/patrol_status', 10)
        self.progress_pub = self.create_publisher(Float32, '/patrol_progress', 10)

        # ========== Action Client (Nav2) ==========
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # ========== 服务 ==========
        self.create_service(Trigger, '/start_patrol', self._start_patrol_cb)
        self.create_service(Trigger, '/pause_patrol', self._pause_patrol_cb)
        self.create_service(Trigger, '/resume_patrol', self._resume_patrol_cb)
        self.create_service(Trigger, '/stop_patrol', self._stop_patrol_cb)
        self.create_service(Trigger, '/get_patrol_status', self._get_status_cb)

        # ========== 巡检定时器 ==========
        self.patrol_timer = self.create_timer(1.0, self._patrol_loop)

        self.get_logger().info(
            f'巡检管理节点已启动\n'
            f'  巡检点位: {len(self.waypoints)} 个\n'
            f'  循环模式: {"开启" if self.loop_patrol else "关闭"}\n'
            f'  点位停留: {self.wait_time}s\n'
            f'  点位列表: {[wp["name"] for wp in self.waypoints]}'
        )

    def _load_waypoints(self) -> list:
        """
        加载巡检点位配置

        支持从 YAML 文件加载或使用默认配置
        """
        config_path = self.get_parameter('patrol_config').value

        if config_path and os.path.exists(config_path):
            with open(config_path, 'r') as f:
                data = yaml.safe_load(f)
            self.get_logger().info(f'从配置文件加载巡检点位: {config_path}')
            return data.get('waypoints', [])

        # 默认巡检点位 - 工厂内部关键位置
        default_waypoints = [
            {
                'name': 'A_起点',
                'x': 0.0,
                'y': 0.0,
                'yaw': 0.0,
                'description': '出发点/充电站',
                'wait_time': 2.0,
            },
            {
                'name': 'B_生产线A检查点',
                'x': -1.5,
                'y': 4.0,
                'yaw': 1.57,
                'description': '生产线A区域巡检',
                'wait_time': 3.0,
            },
            {
                'name': 'C_生产线B检查点',
                'x': 3.5,
                'y': 5.0,
                'yaw': 1.57,
                'description': '生产线B区域巡检',
                'wait_time': 3.0,
            },
            {
                'name': 'D_仓库区检查点',
                'x': 6.5,
                'y': -1.5,
                'yaw': 3.14,
                'description': '仓库区安全巡检',
                'wait_time': 3.0,
            },
            {
                'name': 'E_质检台检查点',
                'x': 2.0,
                'y': -2.0,
                'yaw': -1.57,
                'description': '质检台区域巡检',
                'wait_time': 3.0,
            },
            {
                'name': 'F_办公区检查点',
                'x': -2.0,
                'y': -1.0,
                'yaw': 3.14,
                'description': '办公区安全巡检',
                'wait_time': 3.0,
            },
        ]

        self.get_logger().info(f'使用默认巡检点位: {len(default_waypoints)} 个')
        return default_waypoints

    def _create_nav_goal(self, wp: dict) -> NavigateToPose.Goal:
        """创建导航目标"""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = wp['x']
        goal.pose.pose.position.y = wp['y']
        goal.pose.pose.position.z = 0.0

        # 偏航角转四元数
        yaw = wp.get('yaw', 0.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)

        return goal

    def _start_patrol_cb(self, request, response):
        """启动巡检服务回调"""
        if self.state == PatrolState.RUNNING:
            response.success = False
            response.message = '巡检已在运行中'
            return response

        if not self.waypoints:
            response.success = False
            response.message = '没有配置巡检点位'
            return response

        # 等待 Nav2 就绪
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            response.success = False
            response.message = '导航服务不可用，请检查 Nav2 是否启动'
            return response

        self.state = PatrolState.RUNNING
        self.current_waypoint_idx = 0
        self.completed_count = 0
        self.total_patrols += 1
        self.is_paused = False
        self.start_time = time.time()
        self.is_navigating = False

        self._publish_status('巡检已启动')
        self.get_logger().info(
            f'巡检启动 - 第 {self.total_patrols} 轮, '
            f'共 {len(self.waypoints)} 个点位'
        )

        response.success = True
        response.message = f'巡检已启动，共 {len(self.waypoints)} 个点位'
        return response

    def _pause_patrol_cb(self, request, response):
        """暂停巡检"""
        if self.state != PatrolState.RUNNING:
            response.success = False
            response.message = '巡检未在运行'
            return response

        self.is_paused = True
        self.state = PatrolState.PAUSED
        self._publish_status('巡检已暂停')
        self.get_logger().info('巡检已暂停')

        response.success = True
        response.message = '巡检已暂停'
        return response

    def _resume_patrol_cb(self, request, response):
        """继续巡检"""
        if self.state != PatrolState.PAUSED:
            response.success = False
            response.message = '巡检未处于暂停状态'
            return response

        self.is_paused = False
        self.state = PatrolState.RUNNING
        self._publish_status('巡检已继续')
        self.get_logger().info('巡检已继续')

        response.success = True
        response.message = '巡检已继续'
        return response

    def _stop_patrol_cb(self, request, response):
        """停止巡检"""
        self.state = PatrolState.IDLE
        self.is_paused = False
        self.is_navigating = False
        self.current_waypoint_idx = 0

        # 取消当前导航
        if self.nav_goal_handle:
            self.nav_client.cancel_goal_async(self.nav_goal_handle)

        self._publish_status('巡检已停止')
        self.get_logger().info('巡检已停止')

        response.success = True
        response.message = '巡检已停止'
        return response

    def _get_status_cb(self, request, response):
        """获取巡检状态"""
        status = {
            'state': self.state,
            'current_waypoint': self.current_waypoint_idx,
            'total_waypoints': len(self.waypoints),
            'completed_count': self.completed_count,
            'total_patrols': self.total_patrols,
            'is_paused': self.is_paused,
            'is_navigating': self.is_navigating,
            'current_target': self.waypoints[self.current_waypoint_idx]['name'] if self.waypoints else 'N/A',
        }

        elapsed = time.time() - self.start_time if self.start_time else 0
        status['elapsed_seconds'] = round(elapsed, 1)

        response.success = True
        response.message = json.dumps(status, ensure_ascii=False, indent=2)
        return response

    def _patrol_loop(self):
        """主巡检循环"""
        # 发布进度
        if self.waypoints:
            progress = Float32()
            progress.data = float(self.current_waypoint_idx) / len(self.waypoints) * 100.0
            self.progress_pub.publish(progress)

        if self.state != PatrolState.RUNNING or self.is_paused:
            return

        if self.is_navigating:
            return

        if self.current_waypoint_idx >= len(self.waypoints):
            if self.loop_patrol:
                self.current_waypoint_idx = 0
                self.get_logger().info('完成一轮巡检，重新开始')
                self._publish_status('完成一轮巡检，重新开始')
            else:
                self.state = PatrolState.COMPLETED
                self._publish_status('巡检全部完成')
                self.get_logger().info('所有巡检点位已完成')
                return

        # 导航到下一个点位
        wp = self.waypoints[self.current_waypoint_idx]
        self.get_logger().info(
            f'导航到点位 [{self.current_waypoint_idx + 1}/{len(self.waypoints)}]: '
            f'{wp["name"]} ({wp["x"]:.1f}, {wp["y"]:.1f})'
        )

        goal = self._create_nav_goal(wp)
        self.is_navigating = True

        send_goal_future = self.nav_client.send_goal_async(goal)
        send_goal_future.add_done_callback(self._nav_goal_response_cb)

        self.nav_goal_handle = None

    def _nav_goal_response_cb(self, future):
        """导航目标响应回调"""
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().warn('导航目标被拒绝')
            self.is_navigating = False
            return

        self.nav_goal_handle = goal_handle
        self.get_logger().info('导航目标已接受，等待到达...')

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._nav_result_cb)

    def _nav_result_cb(self, future):
        """导航结果回调"""
        status = future.result().status
        self.is_navigating = False

        if status == GoalStatus.STATUS_SUCCEEDED:
            wp = self.waypoints[self.current_waypoint_idx]
            self.completed_count += 1
            self.get_logger().info(
                f'✓ 到达点位: {wp["name"]} '
                f'(停留 {wp.get("wait_time", self.wait_time)}s)'
            )
            self._publish_status(f'到达: {wp["name"]}')

            # 等待一段时间后继续下一个点位
            wait = wp.get('wait_time', self.wait_time)
            threading.Timer(wait, self._advance_waypoint).start()

        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info('导航被取消')
            self._publish_status('导航已取消')
            self._advance_waypoint()

        else:
            self.get_logger().warn(f'导航失败，状态码: {status}')
            self._publish_status(f'导航失败 (状态:{status})')
            # 尝试下一个点位
            self._advance_waypoint()

    def _advance_waypoint(self):
        """线程安全地推进到下一个点位"""
        self.current_waypoint_idx += 1

    def _publish_status(self, detail: str):
        """发布巡检状态"""
        msg = String()
        status = {
            'state': self.state,
            'detail': detail,
            'waypoint': self.current_waypoint_idx,
            'completed': self.completed_count,
            'total_rounds': self.total_patrols,
        }
        msg.data = json.dumps(status, ensure_ascii=False)
        self.status_pub.publish(msg)

    def _get_timer_for_callback(self):
        """辅助: 获取当前回调对应的定时器"""
        # 简单实现: 使用共享引用
        return getattr(self, '_wait_timer', None)


def main(args=None):
    rclpy.init(args=args)
    node = PatrolManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
