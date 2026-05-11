import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ============================================================
    # 获取本 launch 文件所在目录，用于定位同目录下的配置文件
    # 注意：youBot 目录不是 ROS2 包，所以用 __file__ 定位
    # 如果你把 youBot 改成了 ROS2 包，可以用：
    #   get_package_share_directory('your_package_name')
    # ============================================================
    launch_dir = os.path.dirname(os.path.abspath(__file__))

    # ============================================================
    # 配置可动态修改的启动参数（可在命令行中覆盖）
    # ============================================================

    # 是否使用仿真时间（Webots 仿真需设为 true，实车设为 false）
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # 地图文件的完整路径（默认使用 youBot 自带的 map.yaml）
    map_dir = LaunchConfiguration(
        'map',
        default=os.path.join(
            launch_dir,
            'map',
            'map.yaml'))

    # Nav2 参数文件的完整路径（包含控制器、规划器、代价地图等所有配置）
    param_dir = LaunchConfiguration(
        'params_file',
        default=os.path.join(
            launch_dir,
            'youbot.yaml'))

    # 机器人初始位姿（可选，用于自动设置 /initialpose）
    initial_pose_x = LaunchConfiguration('initial_pose_x', default='0.0')
    initial_pose_y = LaunchConfiguration('initial_pose_y', default='0.0')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw', default='0.0')

    # ============================================================
    # 核心：引用 nav2_bringup 官方启动文件
    # nav2_bringup 包会帮我们启动所有导航组件，包括：
    #   - map_server（地图服务）
    #   - amcl（自适应蒙特卡洛定位）
    #   - planner_server（全局路径规划）
    #   - controller_server（局部路径规划与控制）
    #   - bt_navigator（行为树导航）
    #   - lifecycle_manager（生命周期管理）
    #
    # 我们只需要传入 3 个参数：地图路径、参数文件路径、是否使用仿真时间
    # nav2_bringup 会自动处理所有内部节点的启动顺序和生命周期
    # ============================================================
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    nav2_launch_file_dir = os.path.join(nav2_bringup_dir, 'launch')

    # ============================================================
    # RVIZ 可视化配置文件路径（可选）
    # 如果你没有自己的 rviz 配置，可以注释掉下面这行和最后的 rviz2 node
    # ============================================================
    rviz_config_dir = os.path.join(
        nav2_bringup_dir,
        'rviz',
        'nav2_default_view.rviz')

    return LaunchDescription([
        # ---- 1. 声明可覆盖的启动参数 ----
        DeclareLaunchArgument(
            'map',
            default_value=map_dir,
            description='地图文件（map.yaml）的完整路径'),

        DeclareLaunchArgument(
            'params_file',
            default_value=param_dir,
            description='Nav2 参数文件（YAML）的完整路径'),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='是否使用仿真时钟（Webots/Gazebo 仿真设为 true）'),

        DeclareLaunchArgument(
            'initial_pose_x',
            default_value='0.0',
            description='机器人初始位置 X (map 坐标系)'),

        DeclareLaunchArgument(
            'initial_pose_y',
            default_value='0.0',
            description='机器人初始位置 Y (map 坐标系)'),

        DeclareLaunchArgument(
            'initial_pose_yaw',
            default_value='0.0',
            description='机器人初始朝向（弧度）'),

        # ---- 2. 引用 nav2_bringup 的标准启动文件 ----
        # IncludeLaunchDescription 会将 nav2_bringup 的整个启动流程
        # 作为子流程嵌入到当前 launch 文件中
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [nav2_launch_file_dir, '/bringup_launch.py']),
            launch_arguments={
                'map': map_dir,
                'use_sim_time': use_sim_time,
                'params_file': param_dir,
                'use_composition': 'False',     # 是否使用节点组合（单进程模式）
                'use_respawn': 'False',         # 节点崩溃后是否自动重启
                'autostart': 'True'             # nav2 启动后自动开始运行
            }.items(),
        ),

        # ---- 3. 自动发布初始位姿（替代手动用 RViz 设置 2D Pose Estimate）----
        # Nav2 启动后等待 3 秒，然后向 /initialpose 发布初始位姿
        # ExecuteProcess(
        #     cmd=[
        #         'python3',
        #         os.path.join(launch_dir, 'set_initial_pose.py'),
        #         initial_pose_x,
        #         initial_pose_y,
        #         initial_pose_yaw,
        #         '3.0'
        #     ],
        #     name='set_initial_pose',
        #     output='screen',
        # ),

        # ---- 4. 启动 RVIZ2 可视化界面（调试用，可注释掉）----
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_dir],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'),
    ])
