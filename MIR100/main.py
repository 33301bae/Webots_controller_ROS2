import os
import sys
import rclpy
import math
import numpy as np
from rclpy.node import Node
from controller import Robot

from sensor import Sensors
from motion_control import MotionControl

# ROS 2 消息类型
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

class WebotsRemoteController(Node):
    def __init__(self):
        super().__init__('webots_remote_controller')
        
        self.robot_name = self.declare_parameter('robot_name', 'Mir100').value
        self.windows_ip = self.declare_parameter('windows_ip', '192.168.50.1').value
        self.port = self.declare_parameter('port', 1234).value

        os.environ['WEBOTS_CONTROLLER_URL'] = f'tcp://{self.windows_ip}:{self.port}/{self.robot_name}'
        
        self.get_logger().info(f'正在连接到远程 Webots: {os.environ["WEBOTS_CONTROLLER_URL"]}')

        try:
            self.robot = Robot()
            self.timestep = int(self.robot.getBasicTimeStep())
            self.get_logger().info(f'成功连接到机器人: {self.robot_name}')
            
            self.motion_control = MotionControl(self.robot, self.timestep)
            self.sensors = Sensors(self.robot, self.timestep)

            # 初始化ROS 2发布器
            self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
            self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
            self.scan_front_pub = self.create_publisher(LaserScan, 'scan_front', 10)
            self.tf_broadcaster = TransformBroadcaster(self)
            self.static_tf_broadcaster = StaticTransformBroadcaster(self)
            
            # 初始化编码器数据和里程计状态
            initial_encoder_left, initial_encoder_right = self.sensors.get_wheel_encoder_data()
            # 确保初始值有效
            self.last_encoder_values = (
                initial_encoder_left if (initial_encoder_left is not None and not math.isnan(initial_encoder_left)) else 0.0,
                initial_encoder_right if (initial_encoder_right is not None and not math.isnan(initial_encoder_right)) else 0.0
            )
            self.x = 0.0
            self.y = 0.0
            self.theta = 0.0
            
            self.create_timer(self.timestep / 1000.0, self.simulation_step)
        except Exception as e:
            self.get_logger().error(f'无法连接到 Webots: {str(e)}')
            sys.exit(1)

    def publish_static_transforms(self):
        """发布机器人传感器相对于机器人的位置 (静态 TF)"""
        now = self.get_clock().now().to_msg()
        
        # 1. 前激光雷达 TF
        t_lidar_front = TransformStamped()
        t_lidar_front.header.stamp = now
        t_lidar_front.header.frame_id = 'base_link'
        t_lidar_front.child_frame_id = 'lidar_front'
        t_lidar_front.transform.translation.x = 0.0
        t_lidar_front.transform.translation.y = 0.0
        t_lidar_front.transform.translation.z = 0.08
        t_lidar_front.transform.rotation.w = 1.0
        
        # 2. IMU TF
        t_imu = TransformStamped()
        t_imu.header.stamp = now
        t_imu.header.frame_id = 'base_link'
        t_imu.child_frame_id = 'imu_link'
        t_imu.transform.translation.x = 0.0
        t_imu.transform.translation.y = 0.0
        t_imu.transform.translation.z = 0.0
        t_imu.transform.rotation.w = 1.0
        
        self.static_tf_broadcaster.sendTransform([t_lidar_front, t_imu])

    def publish_imu(self):
        """发布 IMU 数据"""
        gyro_vals, accel_vals, compass_vals = self.sensors.get_imu_data()

        if (gyro_vals is None or accel_vals is None or compass_vals is None or
            any(math.isnan(val) for val in gyro_vals) or
            any(math.isnan(val) for val in accel_vals) or
            any(math.isnan(val) for val in compass_vals)):
            return

        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = 'imu_link'

        # Orientation: roll/pitch from accelerometer (gravity vector), yaw from compass
        roll = math.atan2(accel_vals[1], accel_vals[2])
        pitch = math.atan2(-accel_vals[0], math.sqrt(accel_vals[1]**2 + accel_vals[2]**2))
        yaw = math.atan2(compass_vals[1], compass_vals[0])
        qx, qy, qz, qw = self.euler_to_quaternion(roll, pitch, yaw)
        imu_msg.orientation.x = qx
        imu_msg.orientation.y = qy
        imu_msg.orientation.z = qz
        imu_msg.orientation.w = qw
        imu_msg.orientation_covariance[0] = 1e-2
        imu_msg.orientation_covariance[4] = 1e-2
        imu_msg.orientation_covariance[8] = 1e-1

        # Angular velocity from gyroscope
        imu_msg.angular_velocity.x = gyro_vals[0]
        imu_msg.angular_velocity.y = gyro_vals[1]
        imu_msg.angular_velocity.z = gyro_vals[2]
        imu_msg.angular_velocity_covariance[0] = 1e-3
        imu_msg.angular_velocity_covariance[4] = 1e-3
        imu_msg.angular_velocity_covariance[8] = 1e-3

        # Linear acceleration from accelerometer
        imu_msg.linear_acceleration.x = accel_vals[0]
        imu_msg.linear_acceleration.y = accel_vals[1]
        imu_msg.linear_acceleration.z = accel_vals[2]
        imu_msg.linear_acceleration_covariance[0] = 1e-2
        imu_msg.linear_acceleration_covariance[4] = 1e-2
        imu_msg.linear_acceleration_covariance[8] = 1e-2

        self.imu_pub.publish(imu_msg)

    def euler_to_quaternion(self, roll, pitch, yaw):
        """欧拉角转四元数"""
        qx = np.sin(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) - np.cos(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
        qy = np.cos(roll/2) * np.sin(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.cos(pitch/2) * np.sin(yaw/2)
        qz = np.cos(roll/2) * np.cos(pitch/2) * np.sin(yaw/2) - np.sin(roll/2) * np.sin(pitch/2) * np.cos(yaw/2)
        qw = np.cos(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
        return qx, qy, qz, qw

    def publish_odometry(self):
        """发布里程计数据 (从编码器获取，计算相对位移)"""
        # 获取当前编码器值
        left_encoder, right_encoder = self.sensors.get_wheel_encoder_data()
        
        # 检查编码器数据是否有效
        if (left_encoder is None or right_encoder is None or 
            math.isnan(left_encoder) or math.isnan(right_encoder) or
            math.isnan(self.last_encoder_values[0]) or math.isnan(self.last_encoder_values[1])):
            # 初始化编码器值或跳过这次更新
            if self.last_encoder_values[0] is None or self.last_encoder_values[1] is None:
                self.last_encoder_values = (0.0, 0.0)
            return
        
        # 计算编码器变化量
        delta_left = left_encoder - self.last_encoder_values[0]
        delta_right = right_encoder - self.last_encoder_values[1]
        
        # 保存当前编码器值作为下一次计算的基准
        self.last_encoder_values = (left_encoder, right_encoder)
        
        # 计算轮子移动距离（假设轮子半径为0.1m，轮距为0.5m）
        wheel_radius = 0.0625
        wheel_base = 0.4452
        delta_s_left = wheel_radius * delta_left
        delta_s_right = wheel_radius * delta_right
        
        # 计算机器人位移
        delta_s = (delta_s_left + delta_s_right) / 2.0
        delta_theta = (delta_s_right - delta_s_left) / wheel_base
        
        # 检查计算结果是否有效
        if math.isnan(delta_s) or math.isnan(delta_theta):
            return
        
        # 更新机器人位姿
        self.x += delta_s * math.cos(self.theta + delta_theta / 2.0)
        self.y += delta_s * math.sin(self.theta + delta_theta / 2.0)
        self.theta += delta_theta
        
        # 发布里程计消息
        odom_msg = Odometry()
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'
        
        # 设置位置
        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.position.z = 0.0
        
        # 设置姿态（四元数）
        qx, qy, qz, qw = self.euler_to_quaternion(0.0, 0.0, self.theta)
        odom_msg.pose.pose.orientation.x = qx
        odom_msg.pose.pose.orientation.y = qy
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw
        
        # 设置速度
        dt = self.timestep / 1000.0
        if dt > 0:
            odom_msg.twist.twist.linear.x = delta_s / dt
            odom_msg.twist.twist.angular.z = delta_theta / dt
        else:
            odom_msg.twist.twist.linear.x = 0.0
            odom_msg.twist.twist.angular.z = 0.0
        
        self.odom_pub.publish(odom_msg)
        
        # 发布TF变换
        t = TransformStamped()
        t.header.stamp = odom_msg.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = odom_msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)

    def publish_lidar(self):
        """发布激光雷达数据"""
        # 获取激光雷达数据
        lidar_front= self.sensors.get_lidar_data()
        
        # 检查激光雷达数据是否有效
        if lidar_front is not None and len(lidar_front) > 0 and not all(math.isnan(x) for x in lidar_front):
            # 发布前激光雷达数据
            scan_front = LaserScan()
            scan_front.header.stamp = self.get_clock().now().to_msg()
            scan_front.header.frame_id = 'lidar_front'
            # 交换angle_min和angle_max以反转角度方向
            scan_front.angle_min = - math.pi / 2
            scan_front.angle_max = math.pi / 2
            scan_front.angle_increment = math.pi / len(lidar_front)
            scan_front.time_increment = 0.0
            scan_front.scan_time = self.timestep / 1000.0
            scan_front.range_min = 0.1
            scan_front.range_max = 30.0
            # 反转激光雷达数据以修复地图镜像问题
            reversed_lidar_front = list(reversed(lidar_front))
            scan_front.ranges = [val if not math.isnan(val) else scan_front.range_max for val in reversed_lidar_front]
            self.scan_front_pub.publish(scan_front)

    def simulation_step(self):
        if self.robot.step(self.timestep) == -1:
            self.get_logger().info('仿真结束')
            sys.exit(0)
        
        if self.motion_control.handle_keyboard_input():
            self.motion_control.update_motor_velocity()
        
        self.publish_static_transforms()

        # 发布传感器数据
        self.publish_imu()
        self.publish_odometry()
        self.publish_lidar()

def main(args=None):
    rclpy.init(args=args)
    node = WebotsRemoteController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
