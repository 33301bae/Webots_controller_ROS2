## 用 map_saver 工具保存占用栅格地图
### 步骤：
1. 启动系统 ：运行 launch_robots.sh 启动整个系统
2. 完成建图 ：控制机器人在环境中移动，完成建图
3. 保存地图 ：
   - 打开一个新终端
   - 执行以下命令：
     
     ```
      source /opt/ros/humble/setup.bash
      ros2 run nav2_map_server map_saver_cli -f /home/bai/Webots_controller_ROS2/MIR100/map
     ```
    