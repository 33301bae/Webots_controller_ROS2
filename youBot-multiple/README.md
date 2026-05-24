# youBot 多机器人控制器 — Webots + ROS2

多机协同场景，支持多台 KUKA youBot 机器人同时运行，每台机器人拥有独立的 ROS2 命名空间，通过 **拍卖算法 (Auction Algorithm)** 实现多目标任务分配与并行导航执行。

---

## 模块说明

### main.py — 多机器人远程控制器

ROS2 节点，支持命名空间隔离，一台机器人对应一个独立节点实例：

- **TCP 远程连接**：通过 `WEBOTS_CONTROLLER_URL=tcp://<IP>:<PORT>/youBot<N>` 连接远程 Webots
- **命名空间隔离**：所有话题和 TF 均按 `/<robot_name>/` 命名空间隔离，避免多机冲突
  - 里程计：`/<robot_name>/odom`
  - 激光雷达：`/<robot_name>/scan`
  - IMU：`/<robot_name>/imu/data`
  - 速度指令：`/<robot_name>/cmd_vel`
- **传感器数据发布**：激光雷达、IMU、里程计、仿真时钟
- **速度控制**：订阅 `/<robot_name>/cmd_vel`，接收 Nav2 速度指令
- **精细对齐接口**：订阅 `align_trigger` 和 `align_target` 话题，触发末位精细对齐
- **TF 广播**：命名空间隔离的 `odom → base_link` 动态变换和传感器静态变换

### motion_control.py — 麦克纳姆轮运动控制

与单机器人版本相同的运动控制逻辑，包含：

- **麦克纳姆轮逆运动学**：`(vx, vy, wz)` → 四轮转速
- **低通滤波**（α=0.15）
- **转弯抑制**（角速度 > 0.3 rad/s 时抑制直行）
- **速度限幅**（±14.8 rad/s）
- **机械臂控制**：5-DOF 机械臂 + 夹爪初始姿态

### sensor.py — 传感器驱动

同单机器人版本，封装 Webots 传感器 API：GPS、LiDAR、IMU、陀螺仪、加速度计、编码器。

### navigation2/ — 多机器人自主导航

#### navigation2_launch.py — 导航栈启动

通过 `nav2_bringup` 启动导航组件，支持命名空间参数：

```bash
ros2 launch navigation2/navigation2_launch.py \
    params_file:=navigation2/youBot1.yaml \
    namespace:=youBot1
```

#### fine_alignment.py — 末位精细对齐

在 Nav2 粗导航到达目标点附近后，提供精确对准：

- **传感器融合**：读取 GPS 获取全局位置，罗盘（Compass）获取当前朝向
- **误差计算**：计算当前位置与目标位置的偏差 `(dx, dy, dyaw)`
- **比例控制**：先旋转对齐朝向，再平移对齐位置
- **局部坐标变换**：将全局位置误差转换到机器人局部坐标系
- **自动停止**：到达目标（误差 < 0.1m）后自动停止并复位滤波器

对齐流程：
```
到达目标点附近 → 旋转对齐朝向 → 平移对齐位置 → 完成
```

#### send_goal.py — 导航目标发送

支持 `--robot` 参数指定机器人命名空间：

```bash
python3 navigation2/send_goal.py --robot youBot1 \
    --x1 -2.0 --y1 -8.0 --yaw1 0.0 \
    --x2 -10.0 --y2 -1.0 --yaw2 -1.57
```

- 顺序导航：先到点1（起点），再到点2（终点）
- 每段导航到达后触发精细对齐 + 倒退动作

#### 导航参数配置

每台机器人有独立的 Nav2 参数文件：

| 文件 | 对应机器人 |
|------|-----------|
| `youBot1.yaml` | youBot1 导航配置 |
| `youBot2.yaml` | youBot2 导航配置 |
| `youBot3.yaml` | youBot3 导航配置 |

### task_allocation/ — 多机任务分配

基于 **拍卖算法 (Auction Algorithm)** 实现多目标任务分配，支持机器人数量少于任务数量的场景。

#### task_allocation_launch.py — 拍卖算法核心

算法参考 Bertsekas (1981) 并行拍卖算法：

- **算法原理**：
  - 多轮迭代，每轮所有机器人对其最优任务出价
  - 出价 = 任务价值 - 任务当前价格
  - 价值函数：`价值 = -(dist(机器人→起点) + dist(起点→终点))`
  - 边际成本递增机制确保负载均衡
- **核心参数**：
  - `epsilon`：调价步长，越大负载均衡越强（建议 0.1~1.0）
  - `seed`：随机种子，用于可重复实验
- **完整日志**：每轮竞标详情、获胜者、出价、累积成本和剩余任务数
- **分配指标**：总路程、各机器人任务数、平均路程、负载标准差

```bash
# 独立运行拍卖算法
python3 task_allocation/task_allocation_launch.py

# 指定机器人数量和任务数量
python3 task_allocation/task_allocation_launch.py --robots robot1,robot2 --tasks 8

# 以 shell 命令格式输出
python3 task_allocation/task_allocation_launch.py --format shell
```

#### run_auction_navigation.py — 分配 + 导航执行

集成任务分配与导航执行：

- 从预定义候选点池随机采样生成任务（起点 + 终点对）
- 每个任务包含两段导航：先到起点对齐，再到终点对齐
- 多机器人并行执行，每个机器人串行处理分配的任务序列
- 支持 JSON 文件自定义任务点
- 支持 `--dry-run` 模式仅预览分配结果

```bash
# 默认执行
python3 task_allocation/run_auction_navigation.py

# 从 JSON 文件加载自定义任务
python3 task_allocation/run_auction_navigation.py --tasks custom_tasks.json

# 仅预览分配结果
python3 task_allocation/run_auction_navigation.py --dry-run

# 指定 ε 和随机种子
python3 task_allocation/run_auction_navigation.py --epsilon 0.8 --seed 42
```

#### 任务模型

每个任务 = **起点 (start)** + **终点 (goal)**，机器人执行流程：

```
导航到起点 → 触发精细对齐 → 后退撤离 → 导航到终点 → 再次精细对齐 → 任务完成
```

---

## 启动流程

```bash
cd youBot-multiple
./launch_robots.sh
```

启动顺序：
1. 多个 youBot 远程控制器（youBot1、youBot2、youBot3）
2. 各机器人独立 Nav2 实例（独立命名空间和参数文件）
3. 拍卖算法分配任务
4. 各机器人并行执行导航任务

### 手动启动（分步）

```bash
# 终端 1：启动机器人控制器
for i in {1..3}; do
    python3 main.py --ros-args \
        -r __node:=webots_controller_youBot$i \
        -r /tf:=/youBot${i}/tf \
        -r /tf_static:=/youBot${i}/tf_static \
        -p robot_name:=youBot$i \
        -p windows_ip:=192.168.50.1 \
        -p port:=1234 &
    sleep 2
done

# 终端 2：启动各机器人 Nav2
ros2 launch navigation2/navigation2_launch.py \
    params_file:=navigation2/youBot1.yaml namespace:=youBot1 &
sleep 5
ros2 launch navigation2/navigation2_launch.py \
    params_file:=navigation2/youBot2.yaml namespace:=youBot2 &
sleep 5
ros2 launch navigation2/navigation2_launch.py \
    params_file:=navigation2/youBot3.yaml namespace:=youBot3 &

# 终端 3：运行任务分配
python3 task_allocation/run_auction_navigation.py
```

---

## 配置参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `robot_name` | youBot | Webots 中的机器人名称（自动编号） |
| `windows_ip` | 192.168.80.1 | Webots 主机 IP |
| `port` | 1234 | 控制器端口（所有机器人共用） |
| `use_sim_time` | True | 是否使用仿真时间 |

### 拍卖算法参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `epsilon` | 0.5 | 调价步长，越大负载均衡越强 |
| `seed` | None | 随机种子，可重复实验 |
