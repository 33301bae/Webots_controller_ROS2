#!/usr/bin/env python3
import rclpy
import sys
import math
import time
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped


class InitialPosePublisher(Node):
    def __init__(self):
        super().__init__('initial_pose_publisher')
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    def publish_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[35] = 0.25
        self.pub.publish(msg)
        self.get_logger().info(f'\u5df2\u8bbe\u7f6e\u521d\u59cb\u4f4d\u59ff: x={x}, y={y}, yaw={yaw}')


def main():
    rclpy.init()
    node = InitialPosePublisher()

    args = sys.argv[1:]
    x = float(args[0]) if len(args) > 0 else 0.0
    y = float(args[1]) if len(args) > 1 else 0.0
    yaw = float(args[2]) if len(args) > 2 else 0.0
    delay = float(args[3]) if len(args) > 3 else 3.0

    time.sleep(delay)

    node.publish_pose(x, y, yaw)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()