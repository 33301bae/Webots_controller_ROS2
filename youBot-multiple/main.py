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
from geometry_msgs.msg import TransformStamped, Twist, Point
from std_msgs.msg import Bool
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from navigation2.fine_alignment import AlignmentNavigator

class WebotsRemoteController(Node):
    def __init__(self):
        super().__init__('webots_remote_controller')
        
        self.robot_name = self.declare_parameter('robot_name', 'youBot').value
        self.windows_ip = self.declare_parameter('windows_ip', '192.168.50.1').value
        self.port = self.declare_parameter('port', 1234).value
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)

        os.environ['WEBOTS_CONTROLLER_URL'] = f'tcp://{self.windows_ip}:{self.port}/{self.robot_name}'
        
        self.get_logger().info(f'正在连接到远程 Webots: {os.environ["WEBOTS_CONTROLLER_URL"]}')

        try:
            self.robot = Robot()
            self.timestep = int(self.robot.getBasicTimeStep())
            self.get_logger().info(f'成功连接到机器人: {self.robot_name}')

            self.motion_control = MotionControl(self.robot, self.timestep)
            self.sensors = Sensors(self.robot, self.timestep)
            self.alignment_navigator = AlignmentNavigator(self.robot, self.sensors, self.motion_control)
            
            # 初始化ROS 2发布器 (使用 robot_name 作为命名空间)
            self.odom_pub = self.create_publisher(Odometry, f'/{self.robot_name}/odom', 10)
            self.imu_pub = self.create_publisher(Imu, f'/{self.robot_name}/imu/data', 10)
            self.scan_pub = self.create_publisher(LaserScan, f'/{self.robot_name}/scan', 10)
            self.clock_pub = self.create_publisher(Clock, '/clock', 10)
            self.tf_broadcaster = TransformBroadcaster(self)
            self.static_tf_broadcaster = StaticTransformBroadcaster(self)
            
            # 初始化编码器数据和里程计状态
            self.last_encoder_values = self.sensors.get_encoder_values()
            self.x = 0.0
            self.y = 0.0
            self.theta = 0.0

            self.cmd_vel_sub = self.create_subscription(Twist, f'/{self.robot_name}/cmd_vel', self.cmd_vel_callback, 10)

            self.align_trigger_sub = self.create_subscription(
                Bool, f'/{self.robot_name}/align_trigger',
                self.align_trigger_callback, 10)
            self.align_target_sub = self.create_subscription(
                Point, f'/{self.robot_name}/align_target',
                self.align_target_callback, 10)
            self.align_done_pub = self.create_publisher(
                Bool, f'/{self.robot_name}/align_done', 10)
            self.alignment_pending = False
            self.align_target_x = 0.0
            self.align_target_y = 0.0
            self.align_target_yaw = 0.0

            self.backup_pending = False
            self.BACKUP_VELOCITY = -0.3
            self.BACKUP_DISTANCE = 0.5
            self.backup_start_x = 0.0
            self.backup_start_y = 0.0
            self.backup_start_theta = 0.0

            self.grasp_pending = False
            self.grasp_stage = 0
            self.grasp_timer = 0
            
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
        # KUKA youBot 麦克纳姆轮底盘参数 (与 motion_control.py 保持一致)
        wheel_radius = 0.05          # 轮子半径 (m)
        wheel_base_half = 0.228      # 前后轮距的一半 Lx (m)
        wheel_track_half = 0.158     # 左右轮距的一半 Ly (m)
        lever_arm = wheel_base_half + wheel_track_half  # Lx+Ly
        
        # 获取当前编码器值
        current_encoder_values = self.sensors.get_encoder_values()
        
        # 计算编码器增量 (弧度)
        encoder_diff = [current_encoder_values[i] - self.last_encoder_values[i] for i in range(4)]
        
        # 计算每个轮子的线位移 = 编码器增量 * 轮子半径 (m)
        d = [diff * wheel_radius for diff in encoder_diff]
        
        # 麦克纳姆轮正运动学 (从四轮位移反求机器人速度)
        # 轮子顺序: 1-右前(RF), 2-左前(LF), 3-右后(RR), 4-左后(LR)
        # 逆运动学: wheel = r⁻¹ (vx ± vy ± L*wz)
        #   1 (RF): vx - vy - L*wz
        #   2 (LF): vx + vy + L*wz
        #   3 (RR): vx + vy - L*wz
        #   4 (LR): vx - vy + L*wz
        # → 正运动学:
        #   vx = (d1 + d2 + d3 + d4) / (4 * r)
        #   vy = (-d1 + d2 + d3 - d4) / (4 * r)
        #   wz = (-d1 + d2 - d3 + d4) / (4 * L * r)
        #   注意: d_i 已经是线位移 (包含 r 因子), 所以分母中无需再除以 r
        
        # 计算时间间隔 (s)
        dt = self.timestep / 1000.0
        
        # 每个 timestep 的位移增量 (dx, dy, dtheta)
        dx_robot = (d[0] + d[1] + d[2] + d[3]) / 4.0
        dy_robot = (d[0] - d[1] - d[2] + d[3]) / 4.0
        dtheta = (d[0] - d[1] + d[2] - d[3]) / (4.0 * lever_arm)
        
        # 从机器人坐标系转换到全局坐标系
        delta_x = dx_robot * math.cos(self.theta) - dy_robot * math.sin(self.theta)
        delta_y = dx_robot * math.sin(self.theta) + dy_robot * math.cos(self.theta)
        delta_theta = dtheta
        
        # 更新位置和姿态
        self.x += delta_x
        self.y += delta_y
        self.theta += delta_theta
        
        # 确保theta在[-pi, pi]范围内
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))
        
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
        
        # 设置速度 (位移/时间 = 速度)
        if dt > 0:
            odom.twist.twist.linear.x = dx_robot / dt
            odom.twist.twist.linear.y = dy_robot / dt
            odom.twist.twist.angular.z = dtheta / dt
        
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

    def align_trigger_callback(self, msg):
        if msg.data:
            self.alignment_pending = True

    def align_target_callback(self, msg):
        self.align_target_x = msg.x
        self.align_target_y = msg.y
        self.align_target_yaw = msg.z

    def cmd_vel_callback(self, msg):
        if self.alignment_pending or self.grasp_pending or self.backup_pending:
            return
        self.motion_control.set_velocity(msg.linear.x, msg.linear.y, msg.angular.z)

    def simulation_step(self):
        if self.robot.step(self.timestep) == -1:
            self.get_logger().info('仿真结束')
            sys.exit(0)
        if self.robot_name == 'youBot1':
            clock_msg = Clock()
            clock_msg.clock = self.get_clock().now().to_msg()
            self.clock_pub.publish(clock_msg)

        # 发布里程计数据
        self.publish_odometry()
        # 发布静态变换
        self.publish_static_transforms()
        # 发布IMU数据
        self.publish_imu()
        # 发布激光雷达数据
        self.publish_lidar()

        if self.alignment_pending:
            target_pos = (self.align_target_x, self.align_target_y)
            target_yaw = self.align_target_yaw
            aligned = self.alignment_navigator.align_to(target_pos, target_yaw)
            if aligned:
                self.alignment_pending = False
                self.motion_control.reset_filter()
                self.grasp_pending = True
                self.grasp_stage = 0
                self.grasp_timer = 0

        if self.grasp_pending:
            step_ms = self.timestep
            if self.grasp_stage == 0:
                self.motion_control.gripper_release()
                self.motion_control.arm_set_height('front_cardboard')
                self.grasp_timer += 1
                if self.grasp_timer * step_ms >= 6000:
                    self.grasp_stage = 1
                    self.grasp_timer = 0
            elif self.grasp_stage == 1:
                self.motion_control.gripper_grip()
                self.grasp_timer += 1
                if self.grasp_timer * step_ms >= 2000:
                    self.grasp_stage = 2
                    self.grasp_timer = 0
            elif self.grasp_stage == 2:
                self.motion_control.arm_set_height('back_plate_low')
                self.grasp_timer += 1
                if self.grasp_timer * step_ms >= 5000:
                    self.grasp_stage = 3
                    self.grasp_timer = 0
            elif self.grasp_stage == 3:
                self.motion_control.gripper_release()
                self.grasp_timer += 1
                if self.grasp_timer * step_ms >= 2000:
                    self.grasp_stage = 4
                    self.grasp_timer = 0
            elif self.grasp_stage == 4:
                self.motion_control.arm_reset()
                self.grasp_timer += 1
                if self.grasp_timer * step_ms >= 5000:
                    self.grasp_pending = False
                    self.grasp_timer = 0
                    self.backup_pending = True
                    self.backup_start_x = self.x
                    self.backup_start_y = self.y
                    self.backup_start_theta = self.theta

        if self.backup_pending:
            self.motion_control.set_velocity_no_filter(self.BACKUP_VELOCITY, 0.0, 0.0)
            dx = self.x - self.backup_start_x
            dy = self.y - self.backup_start_y
            cos_t = math.cos(self.backup_start_theta)
            sin_t = math.sin(self.backup_start_theta)
            forward_disp = dx * cos_t + dy * sin_t
            if forward_disp <= -self.BACKUP_DISTANCE:
                self.backup_pending = False
                self.motion_control.reset_filter()
                msg = Bool()
                msg.data = True
                self.align_done_pub.publish(msg)

        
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
