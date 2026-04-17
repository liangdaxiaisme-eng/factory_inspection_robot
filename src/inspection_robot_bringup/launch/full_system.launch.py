#!/usr/bin/env python3
"""
full_system.launch.py - 完整系统启动文件

启动完整的巡检机器人系统:
  - 仿真环境 (激光雷达 + 里程计 + 底盘)
  - 导航系统 (Nav2: AMCL + 路径规划 + 局部避障)
  - 巡检系统 (多点巡检 + 任务调度 + 状态监控)
  - 可视化 (RViz2)
"""

import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    GroupAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_bringup = get_package_share_directory('inspection_robot_bringup')
    pkg_simulation = get_package_share_directory('inspection_robot_simulation')
    pkg_nav = get_package_share_directory('inspection_robot_nav')
    pkg_patrol = get_package_share_directory('inspection_robot_patrol')
    pkg_monitor = get_package_share_directory('inspection_robot_monitor')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_file = LaunchConfiguration('map')

    # ========== 1. 仿真环境 (功能点 7) ==========
    simulation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_simulation, 'launch', 'sim_robot.launch.py')
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # ========== 2. 导航系统 (功能点 2, 3, 4) ==========
    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_nav, 'launch', 'nav2.launch.py')
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': map_file,
            'autostart': 'true',
        }.items(),
    )

    # ========== 3. 巡检系统 (功能点 5, 6, 9) ==========
    patrol_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_patrol, 'launch', 'patrol.launch.py')
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # ========== 4. 可视化监控 (功能点 6) ==========
    monitor_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_monitor, 'launch', 'monitor.launch.py')
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(pkg_bringup, 'maps', 'factory_map.yaml'),
            description='地图 YAML 文件路径',
        ),
        simulation_launch,
        nav_launch,
        patrol_launch,
        monitor_launch,
    ])
