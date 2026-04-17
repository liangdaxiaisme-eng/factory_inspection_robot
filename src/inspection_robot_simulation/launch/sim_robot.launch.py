import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    initial_x = LaunchConfiguration('initial_x')
    initial_y = LaunchConfiguration('initial_y')

    # 机器人仿真节点 (集成激光雷达+里程计+运动控制)
    sim_robot = Node(
        package='inspection_robot_simulation',
        executable='sim_robot',
        name='sim_robot',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'scan_range_max': 12.0,
            'scan_range_min': 0.12,
            'scan_num_readings': 360,
            'scan_frequency': 10.0,
            'noise_stddev': 0.02,
            'wheel_separation': 0.4,
            'wheel_radius': 0.065,
            'max_linear_vel': 0.5,
            'max_angular_vel': 1.0,
        }],
    )

    # 工厂环境可视化
    factory_env = Node(
        package='inspection_robot_simulation',
        executable='sim_factory_env',
        name='sim_factory_env',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # Robot State Publisher
    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('inspection_robot_description'),
                'launch', 'display.launch.py'
            )
        ]),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        sim_robot,
        factory_env,
        description_launch,
    ])
