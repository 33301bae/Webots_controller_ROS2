import os
import sys
import rclpy
import math
import numpy as np
from rclpy.node import Node
from controller import Keyboard, Robot

from sensor import Sensors
from motion_control import MotionControl

# ROS 2 消息类型
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

class WebotsRemoteController(Node):
    def __init__(self):
        super().__init__('webots_remote_controller')
        
        self.robot_name = self.declare_parameter('robot_name', 'youBot').value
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

            # 键盘监听初始化
            self.keyboard = self.robot.getKeyboard()
            self.keyboard.enable(self.timestep)
            self.get_logger().info('键盘监听已启用，请在 Webots 仿真窗口中输入方向键')
            
            # 初始化ROS 2发布器
            self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
            self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
            self.scan_pub = self.create_publisher(LaserScan, 'scan', 10)
            self.tf_broadcaster = TransformBroadcaster(self)
            self.static_tf_broadcaster = StaticTransformBroadcaster(self)
            
            # 初始化编码器数据和里程计状态
            self.last_encoder_values = self.sensors.get_encoder_values()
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
        
        # 1. Lidar TF
        t_lidar = TransformStamped()
        t_lidar.header.stamp = now
        t_lidar.header.frame_id = 'base_link'
        t_lidar.child_frame_id = 'lidar'
        t_lidar.transform.translation.x = 0.0
        t_lidar.transform.translation.y = 0.0
        t_lidar.transform.translation.z = 0.2
        t_lidar.transform.rotation.w = 1.0
        
        # 2. IMU TF
        t_imu = TransformStamped()
        t_imu.header.stamp = now
        t_imu.header.frame_id = 'base_link'
        t_imu.child_frame_id = 'imu_link'
        t_imu.transform.translation.x = 0.0
        t_imu.transform.translation.y = 0.0
        t_imu.transform.translation.z = 0.0
        t_imu.transform.rotation.w = 1.0
        
        self.static_tf_broadcaster.sendTransform([t_lidar, t_imu])

    def publish_imu(self):
        """发布 IMU 数据"""
        imu_vals, gyro_vals, accel_vals = self.sensors.getIMU()

        if imu_vals is None:
            return
            
        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = 'imu_link'
        
        # Orientation (Webots returns roll, pitch, yaw)
        qx, qy, qz, qw = self.euler_to_quaternion(imu_vals[0], imu_vals[1], imu_vals[2])
        imu_msg.orientation.x = qx
        imu_msg.orientation.y = qy
        imu_msg.orientation.z = qz
        imu_msg.orientation.w = qw
        
        # Angular velocity
        if gyro_vals:
            imu_msg.angular_velocity.x = gyro_vals[0]
            imu_msg.angular_velocity.y = gyro_vals[1]
            imu_msg.angular_velocity.z = gyro_vals[2]
            
        # Linear acceleration
        if accel_vals:
            imu_msg.linear_acceleration.x = accel_vals[0]
            imu_msg.linear_acceleration.y = accel_vals[1]
            imu_msg.linear_acceleration.z = accel_vals[2]
            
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
        # 麦轮底盘参数 (根据Youbot模型调整)
        wheel_radius = 0.05  # 轮子半径 (m)
        wheel_base = 0.158     # 前后轮距 (m)
        wheel_track = 0.228    # 左右轮距 (m)
        # 获取当前编码器值
        current_encoder_values = self.sensors.get_encoder_values()
        
        # 计算编码器增量
        encoder_diff = [current_encoder_values[i] - self.last_encoder_values[i] for i in range(4)]
        
        # 计算每个轮子的线位移
        wheel_displacements = [diff * wheel_radius for diff in encoder_diff]
        
        # 麦轮底盘运动学模型 (逆向计算)
        # 轮子顺序：1-右前, 2-左前, 3-右后, 4-左后
        vx = (wheel_displacements[0] + wheel_displacements[1] + wheel_displacements[2] + wheel_displacements[3]) / 4.0
        vy = (wheel_displacements[0] - wheel_displacements[1] - wheel_displacements[2] + wheel_displacements[3]) / 4.0
        rotation_radius = math.sqrt((wheel_base/2)**2 + (wheel_track/2)**2)
        wz = (-wheel_displacements[0] + wheel_displacements[1] - wheel_displacements[2] + wheel_displacements[3]) / (4.0 * rotation_radius)
        
        # 计算时间间隔
        dt = self.timestep / 1000.0
        
        # 计算位移
        delta_x = (vx * math.cos(self.theta) - vy * math.sin(self.theta)) * dt
        delta_y = (vx * math.sin(self.theta) + vy * math.cos(self.theta)) * dt
        delta_theta = wz * dt
        
        # 更新位置和姿态
        self.x += delta_x
        self.y += delta_y
        self.theta += delta_theta
        
        # 确保theta在[-pi, pi]范围内
        self.theta =  math.atan2(math.sin(self.theta), math.cos(self.theta))
        
        # 创建里程计消息
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        
        # 设置位置
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        
        # 设置姿态 (四元数)
        qx, qy, qz, qw = self.euler_to_quaternion(0, 0, self.theta)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        
        # 设置速度
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        
        # 发布里程计消息
        self.odom_pub.publish(odom)
        
        # 发布TF变换
        t = TransformStamped()
        t.header.stamp = odom.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)
        
        # 更新上次编码器值
        self.last_encoder_values = current_encoder_values

    def publish_lidar(self):
        """发布激光雷达数据"""
        ranges = self.sensors.get_lidar_values()
        info = self.sensors.get_lidar_info()
        
        if ranges and info:
            scan = LaserScan()
            scan.header.stamp = self.get_clock().now().to_msg()
            scan.header.frame_id = 'lidar'
            
            # Webots Lidar 参数转换
            # 注意：Webots 的激光数据是从右向左的，需要反转以符合 ROS 标准
            scan.angle_min = -info['fov'] / 2.0
            scan.angle_max = info['fov'] / 2.0
            scan.angle_increment = info['fov'] / info['horizontal_resolution']
            scan.range_min = info['min_range']
            scan.range_max = info['max_range']
            
            # Webots 返回的 ranges 可能包含多层，2D SLAM 我们取第一层
            num_points = info['horizontal_resolution']
            # 反转激光数据顺序 (Webots 是右→左，ROS 是左→右)
            scan.ranges = [float(r) for r in reversed(ranges[:num_points])]
            
            self.scan_pub.publish(scan)

    def simulation_step(self):
        if self.robot.step(self.timestep) == -1:
            self.get_logger().info('仿真结束')
            sys.exit(0)
        
        # 发布里程计数据
        self.publish_odometry()
        # 发布静态变换
        self.publish_static_transforms()
        # 发布IMU数据
        self.publish_imu()
        # 发布激光雷达数据
        self.publish_lidar()

         # 处理键盘输入
        self.process_keyboard_input()

    def process_keyboard_input(self):
        """处理键盘输入，控制机器人运动"""
        key = self.keyboard.getKey()
        
        if key == ord(' '):
            self.motion_control.set_velocity(0.0, 0.0, 0.0)
            self.linear_speed = 0.0
            self.angular_speed = 0.0
            return
        
        if key == Keyboard.UP:
            self.linear_speed = 10.0
            self.angular_speed = 0.0
            self.motion_control.set_velocity(self.linear_speed, self.angular_speed, 0.0)
        elif key == Keyboard.DOWN:
            self.linear_speed = -10.0
            self.angular_speed = 0.0
            self.motion_control.set_velocity(self.linear_speed, self.angular_speed, 0.0)
        elif key == Keyboard.LEFT:
            self.linear_speed = 0.0
            self.angular_speed = 0.0
            self.motion_control.set_velocity(0.0, 10.0, 0.0)
        elif key == Keyboard.RIGHT:
            self.linear_speed = 0.0
            self.angular_speed = 0.0
            self.motion_control.set_velocity(0.0, -10.0, 0.0)
        elif key == ord('Q') or key == ord('q'):
            self.linear_speed = 0.0
            self.angular_speed = 0.0
            self.motion_control.set_velocity(2.0, 0.0, -0.8)
        elif key == ord('E') or key == ord('e'):
            self.linear_speed = 0.0
            self.angular_speed = 0.0
            self.motion_control.set_velocity(2.0, 0.0, 0.8)
        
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
