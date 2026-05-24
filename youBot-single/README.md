# youBot 单机器人控制器 — Webots + ROS2

KUKA youBot 是一款配备麦克纳姆轮的全向移动机器人（含 5 自由度机械臂和夹爪），本控制器通过 TCP 远程连接 Webots 仿真环境，采集传感器数据并发布到 ROS2 话题，结合 Nav2 导航栈实现自主导航。

---

## 模块说明

### main.py — Webots 远程控制器

ROS2 节点，负责连接远程 Webots 仿真环境，实现以下功能：

- **TCP 远程连接**：通过 `WEBOTS_CONTROLLER_URL=tcp://<IP>:<PORT>/youBot` 连接远程 Webots
- **传感器数据发布**：
  - 激光雷达 (`/scan`)：发布 Webots Lidar 距离数据
  - IMU (`/imu/data`)：发布惯性测量单元数据，欧拉角转四元数
  - 里程计 (`/odom`)：基于四轮编码器通过麦克纳姆轮正运动学模型推算位姿
  - 仿真时钟 (`/clock`)：发布 Webots 仿真时间，同步 ROS2 仿真时钟
- **速度控制**：订阅 `/cmd_vel` 话题，接收 Nav2 速度指令
- **TF 广播**：`odom → base_link` 动态变换，`lidar_link → base_link`、`imu_link → base_link` 静态变换

### motion_control.py — 麦克纳姆轮运动控制

针对 KUKA youBot 麦克纳姆轮底盘的运动学控制：

- **逆运动学**：实现标准 KUKA youBot 公式，将 `(vx, vy, wz)` 映射到四轮转速

  轮子布局：`wheel1(右前) / wheel2(左前) \ wheel3(右后) \ wheel4(左后) /`
- **低通滤波**：速度平滑滤波（α=0.15），消除 cmd_vel 突变抖动
- **转弯抑制**：角速度超过阈值时抑制直行分量，实现原地旋转
- **速度限幅**：四轮转速限制在 ±14.8 rad/s
- **机械臂控制**：5-DOF 机械臂初始姿态设置，夹爪初始位置设定

### sensor.py — 传感器驱动

封装 Webots 传感器 API，提供统一数据接口：

| 传感器 | 功能 |
|--------|------|
| GPS | 获取全局位置坐标 |
| 激光雷达 (LiDAR) | 获取距离图像和参数（FOV、分辨率、量程） |
| IMU | 获取 Roll/Pitch/Yaw 姿态角 |
| 陀螺仪 (Gyro) | 获取三轴角速度 |
| 加速度计 (Accelerometer) | 获取三轴线加速度 |
| 轮式编码器 (PositionSensor) | 获取四轮旋转角度，用于里程计推算 |

### navigation2/ — Nav2 自主导航

基于 ROS2 Nav2 导航栈实现完整自主导航功能：

#### navigation2_launch.py — 导航栈启动

通过 `nav2_bringup` 启动完整导航组件：

- **map_server**：加载预构建栅格地图
- **AMCL**：自适应蒙特卡洛定位
- **planner_server**：全局路径规划
- **controller_server**：局部路径规划与控制（DWB）
- **bt_navigator**：行为树导航决策引擎
- **recovery_server**：旋转、后退、等待等恢复行为
- **lifecycle_manager**：管理所有导航节点生命周期

#### youbot.yaml — Nav2 参数配置

包含完整的 Nav2 参数：
- 全局/局部代价地图（尺寸、分辨率、膨胀半径）
- DWB 控制器（速度/加速度限制、姿态控制目标）
- AMCL 定位参数
- 行为树和恢复行为配置

#### send_goal.py — 导航目标发送

通过 `navigate_to_pose` 动作服务器发送导航目标：

- 顺序导航：先导航到起点（点1），再导航到终点（点2）
- 异步动作通信，反馈回调监控进度
- 支持 `--x1`、`--y1`、`--yaw1`、`--x2`、`--y2`、`--yaw2` 参数自定义目标点

---

## 启动流程

```bash
cd youBot-single
./launch_robots.sh
```

启动顺序：
1. youBot 远程控制器（通过 TCP 连接 Webots）
2. Nav2 导航栈
3. 自动发送顺序导航目标（先到起点，再到终点）

### 手动启动（分步）

```bash
# 终端 1：启动控制器
python3 main.py --ros-args -r __node:=webots_controller_youBot \
    -p robot_name:=youBot \
    -p windows_ip:=192.168.50.1 \
    -p port:=1234

# 终端 2：启动 Nav2
ros2 launch navigation2/navigation2_launch.py

# 终端 3：发送导航目标
python3 navigation2/send_goal.py \
    --x1 -2.0 --y1 -8.0 --yaw1 0.0 \
    --x2 -10.0 --y2 -1.0 --yaw2 -1.57
```

---

## 配置参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_name` | youBot | Webots 中的机器人名称 |
| `windows_ip` | 192.168.1.15 | Webots 主机 IP |
| `port` | 1234 | 控制器端口 |
| `use_sim_time` | True | 是否使用仿真时间 |
