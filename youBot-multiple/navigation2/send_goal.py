#!/usr/bin/env python3
"""
导航目标点发送脚本 - 改进版

功能：
  1. 向 Nav2 的 /navigate_to_pose 发送导航目标点
  2. 支持顺序导航：先到点1，再到点2
  3. 使用事件驱动方式，确保导航状态正确更新

用法：
  python3 send_goal.py --x1 1.0 --y1 2.0 --yaw1 0.0 --x2 3.0 --y2 4.0 --yaw2 1.57
  
  # 带机器人名称命名空间
  python3 send_goal.py --x1 1.0 --y1 2.0 --yaw1 0.0 --x2 3.0 --y2 4.0 --yaw2 1.57 --robot youBot_SLAM
"""

import rclpy
import sys
import math
import argparse
import threading
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool
from geometry_msgs.msg import Point


class NavigationGoalSender(Node):
    def __init__(self, robot_namespace=''):
        super().__init__('navigation_goal_sender')
        
        # 确定动作服务名称（是否带命名空间）
        if robot_namespace and robot_namespace != '':
            action_name = f'/{robot_namespace}/navigate_to_pose'
        else:
            action_name = '/navigate_to_pose'
        
        self.get_logger().info(f'连接动作服务器: {action_name}')
        
        # 创建 Nav2 导航动作客户端
        self._action_client = ActionClient(self, NavigateToPose, action_name)
        
        # 导航状态
        self.current_goal_index = 0      # 当前目标点索引 (0:点1, 1:点2)
        self.goal_success = False        # 当前目标是否成功
        self.nav_completed = False       # 所有导航是否完成
        self.nav_failed = False          # 导航是否失败
        
        # 等待动作服务器启动
        self.get_logger().info('正在等待 Nav2 导航动作服务器...')
        if not self._action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Nav2 导航动作服务器连接超时！')
            raise RuntimeError('Nav2 action server not available')
        self.get_logger().info('成功连接到 Nav2 导航动作服务器')

        if robot_namespace and robot_namespace != '':
            align_trigger_topic = f'/{robot_namespace}/align_trigger'
            align_done_topic = f'/{robot_namespace}/align_done'
        else:
            align_trigger_topic = '/align_trigger'
            align_done_topic = '/align_done'

        self.align_trigger_pub = self.create_publisher(Bool, align_trigger_topic, 10)
        self.align_target_pub = self.create_publisher(Point, align_trigger_topic.replace('trigger', 'target'), 10)
        self.align_done_sub = self.create_subscription(Bool, align_done_topic, self.align_done_callback, 10)
        self.waiting_align = False

    def send_goal_callback(self, future):
        """发送目标后的回调"""
        goal_handle = future.result()
        
        if not goal_handle.accepted:
            self.get_logger().error('导航目标被拒绝！')
            self.nav_failed = True
            self.nav_completed = True
            return
        
        self.get_logger().info('✓ 导航目标已接受，正在前往目标点...')
        
        # 等待结果
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)
    
    def get_result_callback(self, future):
        """获取导航结果后的回调"""
        result = future.result()
        
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'✓ 成功到达目标点')
            self.goal_success = True
        else:
            self.get_logger().error(f'✗ 导航失败，状态码: {result.status}')
            self.goal_success = False
        
        # 标记当前导航完成
        self.nav_completed = True
    
    def feedback_callback(self, feedback_msg):
        """导航反馈回调（可选，用于监控导航进度）"""
        feedback = feedback_msg.feedback
        remaining = feedback.distance_remaining
        if remaining is not None:
            self.get_logger().info(f'  剩余距离: {remaining:.2f} m', throttle_duration_sec=2.0)

    def align_done_callback(self, msg):
        if msg.data:
            self.waiting_align = False

    def send_goal(self, x, y, yaw, frame_id='map'):
        """
        发送单个导航目标点（异步）
        
        Args:
            x: 目标点 X 坐标 (m)
            y: 目标点 Y 坐标 (m)
            yaw: 目标朝向角 (rad)
            frame_id: 坐标系 (默认 'map')
        """
        # 重置状态
        self.goal_success = False
        self.nav_completed = False
        
        goal_msg = NavigateToPose.Goal()
        
        goal_msg.pose.header.frame_id = frame_id
        goal_msg.pose.header.stamp = rclpy.time.Time().to_msg()
        
        # 设置位置
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.position.z = 0.0
        
        # 设置朝向 (四元数)
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        
        self.get_logger().info(f'>>> 发送导航目标点: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}')
        
        # 发送目标（异步）
        send_goal_future = self._action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(self.send_goal_callback)

    def navigate_to_points(self, point1, point2):
        """
        顺序导航：先到点1，再到点2
        
        Args:
            point1: 第一个目标点，格式为 (x, y, yaw)
            point2: 第二个目标点，格式为 (x, y, yaw)
        
        Returns:
            bool: 是否成功完成所有导航任务
        """
        self.points = [point1, point2]
        self.current_goal_index = 0
        
        self.get_logger().info('')
        self.get_logger().info('=' * 50)
        self.get_logger().info('  开始顺序导航任务')
        self.get_logger().info(f'  目标点 1: x={point1[0]:.2f}, y={point1[1]:.2f}, yaw={point1[2]:.2f}')
        self.get_logger().info(f'  目标点 2: x={point2[0]:.2f}, y={point2[1]:.2f}, yaw={point2[2]:.2f}')
        self.get_logger().info('=' * 50)
        self.get_logger().info('')
        
        # 发送第一个目标点
        self.get_logger().info('>>> 步骤 1/2: 前往目标点 1')
        x, y, yaw = point1
        self.send_goal(x, y, yaw)


def main():
    parser = argparse.ArgumentParser(description='Nav2 多目标点导航脚本')
    parser.add_argument('--x1', type=float, default=1.0, help='目标点1 X 坐标 (m)')
    parser.add_argument('--y1', type=float, default=2.0, help='目标点1 Y 坐标 (m)')
    parser.add_argument('--yaw1', type=float, default=0.0, help='目标点1 朝向角 (rad)')
    parser.add_argument('--x2', type=float, default=3.0, help='目标点2 X 坐标 (m)')
    parser.add_argument('--y2', type=float, default=4.0, help='目标点2 Y 坐标 (m)')
    parser.add_argument('--yaw2', type=float, default=1.57, help='目标点2 朝向角 (rad)')
    parser.add_argument('--robot', type=str, default='', help='机器人命名空间 (可选)')
    
    args = parser.parse_args()
    
    rclpy.init()
    
    try:
        sender = NavigationGoalSender(robot_namespace=args.robot)
        
        point1 = (args.x1, args.y1, args.yaw1)
        point2 = (args.x2, args.y2, args.yaw2)
        
        # 启动导航
        sender.navigate_to_points(point1, point2)
        
        # 保持 spinning 直到所有导航完成
        while rclpy.ok() and not sender.nav_completed:
            rclpy.spin_once(sender, timeout_sec=0.1)

            if sender.nav_completed:
                if sender.goal_success:
                    sender.get_logger().info(f'✓ 目标点 {sender.current_goal_index + 1} 到达完成')

                    current_point = sender.points[sender.current_goal_index]
                    target_msg = Point()
                    target_msg.x = current_point[0]
                    target_msg.y = current_point[1]
                    target_msg.z = current_point[2]
                    sender.align_target_pub.publish(target_msg)

                    align_msg = Bool()
                    align_msg.data = True
                    sender.align_trigger_pub.publish(align_msg)
                    sender.get_logger().info('  触发精细对齐，等待完成...')
                    sender.waiting_align = True

                    while rclpy.ok() and sender.waiting_align:
                        rclpy.spin_once(sender, timeout_sec=0.1)

                    sender.get_logger().info('  ✓ 对齐完成')
                    sender.get_logger().info('')

                    if sender.current_goal_index == 0:
                        sender.current_goal_index = 1
                        sender.get_logger().info('>>> 步骤 2/2: 前往目标点 2')
                        x, y, yaw = point2
                        sender.send_goal(x, y, yaw)
                    else:
                        sender.get_logger().info('=' * 50)
                        sender.get_logger().info('  所有导航任务已成功完成！')
                        sender.get_logger().info('=' * 50)
                        break

                elif not sender.goal_success:
                    if sender.current_goal_index == 0:
                        sender.get_logger().error('前往目标点 1 失败，终止导航任务')
                    else:
                        sender.get_logger().error('前往目标点 2 失败')
                    break
        
        sender.get_logger().info('导航程序退出')
            
    except Exception as e:
        print(f'导航执行出错: {str(e)}')
        import traceback
        traceback.print_exc()
        sys.exit(1)
    finally:
        if 'sender' in locals():
            sender.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
