import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # 路径配置 - 修正为正确的路径
    cartographer_config_dir = os.path.join('/home/bai/桌面/Webots_controller_ROS2/MIR100', 'Cartographer')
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
            ],
        ),

        # 2. 启动占用网格节点 (Occupancy Grid)，用于生成 2D 地图
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': True}],
            arguments=['-resolution', '0.1'], # 地图分辨率 0.1m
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
