#!/bin/bash

# Webots 所在的 Windows 主机 IP 地址
# 请根据实际情况修改此 IP
WINDOWS_IP="192.168.1.15"
PORT=1234


# 设置 WEBOTS_HOME 环境变量（Ubuntu 上 Webots 的安装路径）
# 这是为了让外部控制器能够找到必要的库文件
export WEBOTS_HOME="/usr/local/webots"

# 禁用 Fast-DDS 共享内存传输，强制走 UDP（沙箱/容器环境避免 SHM 权限错误）
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
export FASTRTPS_DEFAULT_PROFILES_FILE="$SCRIPT_DIR/fastdds_disable_shm.xml"

# 启动机器人控制器，通过 -r 重映射 TF 到各自话题隔离冲突
for i in {1..2}
do
    echo "正在启动 youBot$i 控制器..."
    python3 main.py --ros-args \
        -r __node:=webots_controller_youBot$i \
        -r /tf:=/youBot${i}/tf \
        -r /tf_static:=/youBot${i}/tf_static \
        -p robot_name:=youBot$i -p windows_ip:=$WINDOWS_IP -p port:=$PORT &
    sleep 2
done

# 为每个机器人启动独立的 Nav2 实例（每个机器人需设置各自的初始位姿和参数文件）
echo "正在启动 youBot1 的 Nav2... "
ros2 launch navigation2/navigation2_launch.py \
    params_file:=navigation2/youBot1.yaml \
    namespace:=youBot1 \
    initial_pose_x:=-13.0 \
    initial_pose_y:=-7.0 \
    initial_pose_yaw:=0.0 &
sleep 3

echo "正在启动 youBot2 的 Nav2... "
ros2 launch navigation2/navigation2_launch.py \
    params_file:=navigation2/youBot2.yaml \
    namespace:=youBot2 \
    initial_pose_x:=0.0 \
    initial_pose_y:=8.0 \
    initial_pose_yaw:=0.0 &

# 等待 Nav2 就绪（send_goal.py 内部有 60 秒超时等待，此处不必等太久）
sleep 30

# 对每个机器人执行顺序导航（会自动等待直至 Nav2 动作服务器就绪）
python3 navigation2/send_goal.py --robot youBot1 --x1 -2.0 --y1 -8.0 --yaw1 0.0 --x2 -10.0 --y2 -1.0 --yaw2 -1.57 &
python3 navigation2/send_goal.py --robot youBot2 --x1 -2.0 --y1 -8.0 --yaw1 0.0 --x2 -10.0 --y2 -1.0 --yaw2 -1.57 &

# 等待所有后台进程
wait
