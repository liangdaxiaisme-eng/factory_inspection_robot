import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_patrol = get_package_share_directory('inspection_robot_patrol')
    use_sim_time = LaunchConfiguration('use_sim_time')
    waypoints_file = LaunchConfiguration('waypoints_file')

    # 巡检管理节点 (功能点 5)
    patrol_manager = Node(
        package='inspection_robot_patrol',
        executable='patrol_manager',
        name='patrol_manager',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'patrol_config': waypoints_file,
            'loop_patrol': True,
            'wait_at_waypoint': 3.0,
            'nav_timeout': 60.0,
        }],
    )

    # 任务调度节点 (功能点 9)
    task_scheduler = Node(
        package='inspection_robot_patrol',
        executable='task_scheduler',
        name='task_scheduler',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'stuck_timeout': 10.0,
            'stuck_distance_threshold': 0.05,
            'localization_cov_threshold': 0.5,
        }],
    )

    # 状态监控节点 (功能点 6)
    status_monitor = Node(
        package='inspection_robot_patrol',
        executable='status_monitor',
        name='status_monitor',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('waypoints_file',
                              default_value=os.path.join(pkg_patrol, 'config', 'waypoints.yaml')),
        patrol_manager,
        task_scheduler,
        status_monitor,
    ])
