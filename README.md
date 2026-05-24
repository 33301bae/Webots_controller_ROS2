# Webots + ROS2 机器人控制系统

本项目是一个基于 **Webots 仿真** 与 **ROS2 Humble** 的机器人控制系统，支持单机器人自主导航、多机器人协同任务分配以及 Cartographer SLAM 建图。系统通过 ROS2 桥接 Webots 仿真环境与 Nav2 导航栈，实现从传感器数据采集、运动控制到自主导航与多机调度的完整闭环。

---

## 系统依赖

### 核心环境

| 依赖 | 版本要求 | 说明 |
|------|---------|------|
| Ubuntu | 22.04 | 推荐操作系统 |
| ROS2 | Humble | 机器人操作系统 |
| Webots | R2023b+ | 机器人仿真器（运行于 Windows 主机） |
| Python | 3.10+ | 控制器脚本语言 |

### ROS2 功能包

```bash
# 基础通信
sudo apt install ros-humble-ros-base

# Nav2 导航栈
sudo apt install ros-humble-nav2-bringup ros-humble-navigation2

# Cartographer SLAM
sudo apt install ros-humble-cartographer-ros ros-humble-cartographer-ros-msgs

# TF2 变换库
sudo apt install ros-humble-tf2-ros ros-humble-tf2-geometry-msgs

# 其他工具
sudo apt install ros-humble-slam-toolbox ros-humble-robot-localization
```

### Webots 外部控制器库

在 Ubuntu 上运行控制器需要 Webots 提供的 Python 库：

```bash
export WEBOTS_HOME="/usr/local/webots"
pip install -r $WEBOTS_HOME/lib/controller/python/requirements.txt
```

或手动将 Webots Python 库路径添加到 `PYTHONPATH`：

```bash
export PYTHONPATH="$WEBOTS_HOME/lib/controller/python:$PYTHONPATH"
```

---

## 项目结构

```
Webots_controller_ROS2/
├── README.md                         # 本文件
├── 系统功能说明.md                    # 系统完整功能文档
├── 说明.txt                          # Nav2 配置注意事项
├── map.pgm / map.yaml               # 全局地图文件
│
├── youBot-single/                    # 单 youBot 导航场景
│   ├── main.py                       # Webots 远程控制器主节点
│   ├── motion_control.py             # 麦克纳姆轮运动控制
│   ├── sensor.py                     # 传感器驱动封装
│   ├── Youbot.urdf                   # 机器人 URDF 模型
│   ├── launch_robots.sh              # 一键启动脚本
│   ├── fastdds_disable_shm.xml       # 禁用共享内存传输配置
│   ├── readme                        # 八向移动改造方案记录
│   │
│   ├── Cartographer/                 # Cartographer SLAM 建图（备用）
│   │   ├── cartographer.launch.py    # 启动文件
│   │   ├── cartographer_2d.lua       # SLAM 参数配置
│   │   └── slam.rviz                 # RViz 可视化配置
│   │
│   └── navigation2/                  # Nav2 自主导航
│       ├── navigation2_launch.py     # 导航栈启动文件
│       ├── send_goal.py              # 导航目标发送客户端
│       ├── youbot.yaml               # Nav2 完整参数配置
│       └── map/                      # 导航地图
│           ├── map.pgm / map.yaml
│           └── resize_map.py         # 地图缩放工具
│
├── youBot-multiple/                  # 多 youBot 协同场景
│   ├── main.py                       # 多机器人远程控制器（含命名空间隔离）
│   ├── motion_control.py             # 麦克纳姆轮运动控制（含机械臂控制）
│   ├── sensor.py                     # 传感器驱动封装
│   ├── Youbot.urdf                   # 机器人 URDF 模型
│   ├── launch_robots.sh              # 多机器人一键启动脚本
│   ├── fastdds_disable_shm.xml       # 禁用共享内存传输配置
│   │
│   ├── Cartographer/                 # Cartographer SLAM（同单机器人版本）
│   │
│   ├── navigation2/                  # 多机器人 Nav2 导航
│   │   ├── navigation2_launch.py     # 导航栈启动文件（支持命名空间）
│   │   ├── send_goal.py              # 导航目标发送（支持 --robot 参数）
│   │   ├── fine_alignment.py         # 末位精细对齐模块
│   │   ├── youBot1.yaml             # 机器人1 Nav2 参数
│   │   ├── youBot2.yaml             # 机器人2 Nav2 参数
│   │   ├── youBot3.yaml             # 机器人3 Nav2 参数
│   │   └── map/                      # 导航地图
│   │       ├── map.pgm / map.yaml
│   │       └── resize_map.py         # 地图缩放工具
│   │
│   └── task_allocation/             # 多机任务分配
│       ├── task_allocation_launch.py # 拍卖算法核心实现
│       ├── run_auction_navigation.py # 分配 + 导航执行
│       ├── map.pgm / map.yaml        # 任务分配地图
│       └── task_allocation_launch.py # 任务分配启动文件
│
└── MIR100/                           # MIR100 差速机器人场景
    ├── main.py                       # Webots 远程控制器主节点
    ├── motion_control.py             # 差速运动控制（含键盘操控）
    ├── sensor.py                     # 传感器驱动封装
    ├── launch_robots.sh              # 一键启动脚本
    ├── map_save.md                   # 地图保存说明
    ├── map.pgm / map.yaml            # 已构建的地图
    │
    └── Cartographer/                 # Cartographer SLAM 建图（主用）
        ├── cartographer.launch.py    # 启动文件
        ├── cartographer_2d.lua       # SLAM 参数配置
        └── slam.rviz                 # RViz 可视化配置
```

---

## 启动流程

### 前置准备

1. **启动 Webots 仿真**：在 Windows 主机上打开对应的 Webots 场景文件
2. **确认网络连通**：Ubuntu 控制器与 Windows Webots 主机在同一网络（建议有线连接）
3. **修改 IP 配置**：根据实际网络环境修改各 `launch_robots.sh` 中的 `WINDOWS_IP`

### 场景一：youBot 单机器人导航

```bash
cd youBot-single
./launch_robots.sh
```

启动顺序：
1. youBot 远程控制器
2. Nav2 导航栈
3. 自动发送导航目标点

### 场景二：youBot 多机器人协同

```bash
cd youBot-multiple
./launch_robots.sh
```

启动顺序：
1. 多个 youBot 远程控制器（各独立命名空间）
2. 各机器人独立 Nav2 实例
3. 拍卖算法分配任务并并行执行导航

### 场景三：MIR100 SLAM 建图

```bash
cd MIR100
./launch_robots.sh
```

启动顺序：
1. MIR100 远程控制器
2. Cartographer SLAM + RViz2 可视化

建图完成后，保存地图：

```bash
source /opt/ros/humble/setup.bash
ros2 run nav2_map_server map_saver_cli -f /home/bai/Webots_controller_ROS2/MIR100/map
```

---

## 网络配置

Webots 运行在 Windows 主机上，控制器运行在 Ubuntu 上，通过 TCP 远程连接。

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `windows_ip` | 192.168.50.1 | Webots 主机 IP 地址 |
| `port` | 1234 | Webots 控制器端口 |
| `robot_name` | 各场景不同 | Webots 中的机器人名称 |

环境变量设置：

```bash
export WEBOTS_CONTROLLER_URL=tcp://<IP>:<PORT>/<robot_name>
export WEBOTS_HOME="/usr/local/webots"
export FASTRTPS_DEFAULT_PROFILES_FILE="<项目路径>/fastdds_disable_shm.xml"
```

---

## 坐标系约定

| 坐标系 | 说明 |
|--------|------|
| `map` | 全局地图坐标系（固定） |
| `odom` | 里程计坐标系（基于轮式编码器推算） |
| `base_link` | 机器人本体坐标系 |
| `lidar_link` | 激光雷达坐标系 |
| `imu_link` | IMU 传感器坐标系 |
