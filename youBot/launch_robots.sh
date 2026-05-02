#!/bin/bash

# Webots 所在的 Windows 主机 IP 地址
# 请根据实际情况修改此 IP
WINDOWS_IP="192.168.1.15"
PORT=1234


# 设置 WEBOTS_HOME 环境变量（Ubuntu 上 Webots 的安装路径）
# 这是为了让外部控制器能够找到必要的库文件
export WEBOTS_HOME="/usr/local/webots"

# 启动SLAM建图机器人控制器，通过 -r __node:=... 设置不同的节点名称
echo "正在启动 youBot 控制器..."
python3 main.py --ros-args -r __node:=webots_controller_youBot_SLAM -p robot_name:=youBot_SLAM -p windows_ip:=$WINDOWS_IP -p port:=$PORT &

# 稍等片刻
sleep 2

#  # 启动10个机器人控制器
# for i in {1..10}
# do
#     echo "正在启动 youBot$i 控制器..."
#     python3 main.py --ros-args -r __node:=webots_controller_youBot$i -p robot_name:=youBot$i -p windows_ip:=$WINDOWS_IP -p port:=$PORT &
#     sleep 2
# done

# echo "正在启动 Nav2..."
# ros2 launch navigation2/nav2_bringup.launch.py
# 稍等片刻待地图初始化
sleep 3

# 等待所有后台进程
wait
