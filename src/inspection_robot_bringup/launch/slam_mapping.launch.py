#!/usr/bin/env python3
"""
slam_mapping.launch.py - SLAM 建图启动文件

功能点 1: 环境地图构建功能
  - 通过仿真激光雷达数据进行 SLAM 建图
  - 生成 2D 栅格地图并保存
  - 支持地图编辑与加载
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_slam = get_package_share_directory('inspection_robot_slam')
    pkg_monitor = get_package_share_directory('inspection_robot_monitor')

    use_sim_time = LaunchConfiguration('use_sim_time')

    # SLAM 建图 + 仿真
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_slam, 'launch', 'slam.launch.py')
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # RViz2 可视化
    monitor_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_monitor, 'launch', 'monitor.launch.py')
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        slam_launch,
        monitor_launch,
    ])
