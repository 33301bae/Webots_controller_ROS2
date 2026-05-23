import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # 路径配置 - 使用当前脚本所在目录（相对于项目根目录）
    cartographer_config_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)))
    configuration_basename = 'cartographer_2d.lua'
    rviz_config_dir = os.path.join(cartographer_config_dir, 'slam.rviz')

    return LaunchDescription([
        # 1. 启动 Cartographer 节点
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': True}],
            arguments=[
                '-configuration_directory', cartographer_config_dir,
                '-configuration_basename', configuration_basename,
            ],
            remappings=[
                ('/scan', '/scan_front'),
                ('/odom', '/odom'),
                ('/imu', '/imu/data'),
            ],
        ),

        # 2. 启动占用网格节点 (Occupancy Grid)，用于生成 2D 地图
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': True}],
            arguments=['-resolution', '0.05'], # 地图分辨率 0.05m
        ),

        # 3. 启动 RViz2 并加载预设配置
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_dir],
            parameters=[{'use_sim_time': True}],
            output='screen'
        ),
    ])
