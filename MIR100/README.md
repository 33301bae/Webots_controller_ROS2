# MIR100 控制器 — Webots + ROS2

MIR100 是一款差速轮机器人，本控制器通过 TCP 远程连接 Webots 仿真环境，采集传感器数据并发布到 ROS2 话题，同时支持 Cartographer SLAM 实时建图。

---

## 模块说明

### main.py — Webots 远程控制器

ROS2 节点，负责连接远程 Webots 仿真环境，实现以下功能：

- **TCP 远程连接**：通过 `WEBOTS_CONTROLLER_URL=tcp://<IP>:<PORT>/Mir100` 连接到远程 Webots
- **传感器数据发布**：
  - 激光雷达 (`/scan_front`)：发布 Webots Lidar 距离数据，角度反转以符合 ROS 标准
  - IMU (`/imu/data`)：发布惯性测量单元数据（姿态、角速度、线加速度），欧拉角转四元数
  - 里程计 (`/odom`)：基于差速轮编码器通过正运动学模型推算位姿，发布里程计和 TF 变换
- **速度控制**：订阅 `/cmd_vel` 话题（键盘控制），转发给运动控制器
- **TF 广播**：发布 `odom → base_link` 动态变换和 `lidar_link → base_link`、`imu_link → base_link` 静态变换

### motion_control.py — 差速运动控制

针对 MIR100 差速底盘的运动学控制：

- **差速运动学**：将线速度 `vx` 和角速度 `wz` 转换为左右轮转速
- **键盘控制**：方向键（↑/↓/←/→）控制前进/后退/转向，空格键急停
- **速度限幅**：线速度 ±0.95 m/s，角速度 ±0.3 rad/s，增量式调节

### sensor.py — 传感器驱动

封装 Webots 传感器 API，提供统一数据接口：

| 传感器 | 功能 |
|--------|------|
| GPS | 获取全局位置坐标 |
| 激光雷达 (LiDAR) | 获取距离图像和参数（FOV、分辨率、量程） |
| IMU | 获取 Roll/Pitch/Yaw 姿态角 |
| 陀螺仪 (Gyro) | 获取三轴角速度 |
| 加速度计 (Accelerometer) | 获取三轴线加速度 |
| 罗盘 (Compass) | 获取朝向角度 |
| 轮式编码器 (PositionSensor) | 获取左右轮旋转角度，用于里程计推算 |
| 点云数据 | 获取激光雷达点云 |

### Cartographer/ — SLAM 实时建图

基于 Google Cartographer 实现同步定位与建图：

- **cartographer_node**：核心 SLAM 节点，融合激光雷达和里程计数据
- **occupancy_grid_node**：将 SLAM 内部地图转换为 ROS 占用栅格地图（分辨率 0.05m）
- **话题重映射**：`/scan` → `/scan_front`、`/odom` → `/odom`、`/imu` → `/imu/data`
- 自动启动 RViz2 加载预设可视化配置
- Lua 配置文件包含完整的 TRAJECTORY_BUILDER 和 POSE_GRAPH 参数

---

## 启动流程

```bash
cd MIR100
./launch_robots.sh
```

启动顺序：
1. MIR100 远程控制器（通过 TCP 连接 Webots）
2. Cartographer SLAM 算法
3. RViz2 可视化界面

### 手动启动（分步）

```bash
# 终端 1：启动控制器
python3 main.py --ros-args -r __node:=webots_controller_Mir100 \
    -p robot_name:=Mir100 \
    -p windows_ip:=192.168.50.1 \
    -p port:=1234

# 终端 2：启动 SLAM
ros2 launch ./Cartographer/cartographer.launch.py
```

### 保存地图

建图完成后，在另一终端执行：

```bash
source /opt/ros/humble/setup.bash
ros2 run nav2_map_server map_saver_cli -f /home/bai/Webots_controller_ROS2/MIR100/map
```

### 键盘操控

在 Webots 仿真窗口中点击鼠标激活键盘，然后：

| 按键 | 动作 |
|------|------|
| ↑ | 加速前进 |
| ↓ | 加速后退 |
| ← | 左转 |
| → | 右转 |
| Space | 急停 |

---

## 配置参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_name` | Mir100 | Webots 中的机器人名称 |
| `windows_ip` | 192.168.50.1 | Webots 主机 IP |
| `port` | 1234 | 控制器端口 |
