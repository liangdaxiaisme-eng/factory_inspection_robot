#!/usr/bin/env python3
"""
demo_all_features.launch.py - 全功能演示启动文件

启动所有功能模块进行综合演示:
  1. 环境地图构建 (SLAM)
  2. 自主定位 (AMCL)
  3. 自主路径规划 (A*/Dijkstra)
  4. 局部避障 (DWA/TEB)
  5. 多点自动巡检
  6. 状态监控
  7. 仿真硬件数据模拟
  8. 系统模块化与通信
  9. 任务调度
"""

import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_bringup = get_package_share_directory('inspection_robot_bringup')

    full_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_bringup, 'launch', 'full_system.launch.py')
        ]),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    return LaunchDescription([
        LogInfo(msg='========================================'),
        LogInfo(msg=' 工厂分布式智能巡检机器人系统'),
        LogInfo(msg=' 全功能演示模式'),
        LogInfo(msg='========================================'),
        LogInfo(msg='功能列表:'),
        LogInfo(msg='  1. 环境地图构建 (SLAM Toolbox)'),
        LogInfo(msg='  2. 自主定位 (AMCL 粒子滤波)'),
        LogInfo(msg='  3. 自主路径规划 (A* / Dijkstra)'),
        LogInfo(msg='  4. 局部避障 (DWA / TEB)'),
        LogInfo(msg='  5. 多点自动巡检'),
        LogInfo(msg='  6. 状态监控 (RViz2)'),
        LogInfo(msg='  7. 仿真硬件数据模拟'),
        LogInfo(msg='  8. 系统模块化通信 (ROS2)'),
        LogInfo(msg='  9. 任务调度与异常检测'),
        LogInfo(msg='========================================'),
        full_launch,
    ])
