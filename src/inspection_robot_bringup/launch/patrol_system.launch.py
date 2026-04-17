#!/usr/bin/env python3
"""
patrol_system.launch.py - 巡检系统启动文件

启动完整的巡检系统 (需要先有地图):
  - 仿真环境
  - 导航系统 (Nav2)
  - 多点巡检
  - 任务调度
  - 状态监控
  - RViz2
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_bringup = get_package_share_directory('inspection_robot_bringup')

    full_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_bringup, 'launch', 'full_system.launch.py')
        ]),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'map': LaunchConfiguration('map'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(pkg_bringup, 'maps', 'factory_map.yaml'),
            description='地图 YAML 文件路径',
        ),
        full_launch,
    ])
