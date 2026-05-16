import math

class MotionControl:
    def __init__(self, robot, timestep):
        self.robot = robot
        self.timestep = timestep
        
        # KUKA youBot 的运动学参数 (来自 URDF)
        self.wheel_radius = 0.05          # 轮子半径 (m)
        self.wheel_base_half = 0.228      # 前后轮距的一半 (Lx)
        self.wheel_track_half = 0.158     # 左右轮距的一半 (Ly)
        self.lever_arm = self.wheel_base_half + self.wheel_track_half  # Lx+Ly
        
        self.motor_wheel1 = robot.getDevice('wheel1')  # 右前轮 (InteriorWheel)
        self.motor_wheel2 = robot.getDevice('wheel2')  # 左前轮 (ExteriorWheel)
        self.motor_wheel3 = robot.getDevice('wheel3')  # 右后轮 (ExteriorWheel)
        self.motor_wheel4 = robot.getDevice('wheel4')  # 左后轮 (InteriorWheel)
        # 设置电机模式与电机初始速度
        self.motor_wheel1.setPosition(float("inf"))
        self.motor_wheel1.setVelocity(0.0)
        self.motor_wheel2.setPosition(float("inf"))
        self.motor_wheel2.setVelocity(0.0)  
        self.motor_wheel3.setPosition(float("inf"))
        self.motor_wheel3.setVelocity(0.0)
        self.motor_wheel4.setPosition(float("inf"))
        self.motor_wheel4.setVelocity(0.0)
        
        # 用于速度平滑的低通滤波器
        self.last_vx = 0.0
        self.last_vy = 0.0
        self.last_wz = 0.0
        self.filter_alpha = 0.15  # 平滑系数 (越小越平滑)

        # 大幅度转弯抑制直行的参数
        self.turn_angle_threshold = 0.3  # 30度 (弧度)，超过此角速度时抑制直行
        self.min_linear_speed = 0.05       # 最小直行速度阈值 (m/s)，低于此值认为已停止

    def set_velocity(self, vx, vy, wz):
        """设置机器人速度
        使用麦克纳姆轮标准逆运动学公式 (适用于标准 KUKA youBot)
        
        Args:
            vx: 前进/后退线速度 (m/s)
            vy: 横向平移速度 (m/s)，正值为左移 (ROS标准)
            wz: 旋转角速度 (rad/s)
        
        轮子说明:
            wheel1 (RF): 右前 - InteriorWheel (辊子方向 / )
            wheel2 (LF): 左前 - ExteriorWheel (辊子方向 \\ )
            wheel3 (RR): 右后 - ExteriorWheel (辊子方向 \\ )
            wheel4 (LR): 左后 - InteriorWheel (辊子方向 / )
        """
        # 大幅度转弯（超过60°/s时）抑制直行，只原地旋转
        linear_speed = math.sqrt(vx**2 + vy**2)
        if abs(wz) > self.turn_angle_threshold and linear_speed > self.min_linear_speed:
            # 转弯半径过小 → 大幅度转弯 → 只旋转不直行
            vx = 0.0
            vy = 0.0
        elif abs(wz) > 0.3 and linear_speed <= self.min_linear_speed:
            # 纯大幅度旋转时，确保直行速度为0（消除微小噪声）
            vx = 0.0
            vy = 0.0

        # 对输入速度做低通滤波，消除 cmd_vel 的突变抖动
        vx = self.last_vx + self.filter_alpha * (vx - self.last_vx)
        vy = self.last_vy + self.filter_alpha * (vy - self.last_vy)
        wz = self.last_wz + self.filter_alpha * (wz - self.last_wz)
        self.last_vx = vx
        self.last_vy = vy
        self.last_wz = wz
        
        # 标准 KUKA youBot 麦克纳姆轮逆运动学
        # v_wheel = (vx ± vy ± lever_arm * wz) / wheel_radius
        # wheel1 (RF, Interior): vx + vy - lever_arm * wz
        # wheel2 (LF, Exterior): vx - vy + lever_arm * wz
        # wheel3 (RR, Exterior): vx - vy - lever_arm * wz
        # wheel4 (LR, Interior): vx + vy + lever_arm * wz
        inv_r = 1.0 / self.wheel_radius
        v_wheel1 = (vx + vy + self.lever_arm * wz) * inv_r
        v_wheel2 = (vx - vy - self.lever_arm * wz) * inv_r
        v_wheel3 = (vx - vy + self.lever_arm * wz) * inv_r
        v_wheel4 = (vx + vy - self.lever_arm * wz) * inv_r

        # 限制速度在电机极限范围内
        max_speed = 14.8  # rad/s
        v_wheel1 = max(-max_speed, min(max_speed, v_wheel1))
        v_wheel2 = max(-max_speed, min(max_speed, v_wheel2))
        v_wheel3 = max(-max_speed, min(max_speed, v_wheel3))
        v_wheel4 = max(-max_speed, min(max_speed, v_wheel4))

        # 设置 4 个电机的速度 (rad/s)
        self.motor_wheel1.setVelocity(v_wheel1)
        self.motor_wheel2.setVelocity(v_wheel2)
        self.motor_wheel3.setVelocity(v_wheel3)
        self.motor_wheel4.setVelocity(v_wheel4)

    def set_velocity_no_filter(self, vx, vy, wz):
        inv_r = 1.0 / self.wheel_radius
        v_wheel1 = (vx + vy + self.lever_arm * wz) * inv_r
        v_wheel2 = (vx - vy - self.lever_arm * wz) * inv_r
        v_wheel3 = (vx - vy + self.lever_arm * wz) * inv_r
        v_wheel4 = (vx + vy - self.lever_arm * wz) * inv_r

        # 限制速度在电机极限范围内
        max_speed = 14.8  # rad/s
        v_wheel1 = max(-max_speed, min(max_speed, v_wheel1))
        v_wheel2 = max(-max_speed, min(max_speed, v_wheel2))
        v_wheel3 = max(-max_speed, min(max_speed, v_wheel3))
        v_wheel4 = max(-max_speed, min(max_speed, v_wheel4))

        # 设置 4 个电机的速度 (rad/s)
        self.motor_wheel1.setVelocity(v_wheel1)
        self.motor_wheel2.setVelocity(v_wheel2)
        self.motor_wheel3.setVelocity(v_wheel3)
        self.motor_wheel4.setVelocity(v_wheel4)

    def reset_filter(self):
        self.last_vx = 0.0
        self.last_vy = 0.0
        self.last_wz = 0.0
        self.motor_wheel1.setVelocity(0.0)
        self.motor_wheel2.setVelocity(0.0)
        self.motor_wheel3.setVelocity(0.0)
        self.motor_wheel4.setVelocity(0.0)

    def set_motion(self, wheel1_speed, wheel2_speed, wheel3_speed, wheel4_speed):
        """直接设置 4 个电机的速度 (rad/s)"""
        self.motor_wheel1.setVelocity(wheel1_speed)
        self.motor_wheel2.setVelocity(wheel2_speed)
        self.motor_wheel3.setVelocity(wheel3_speed)
        self.motor_wheel4.setVelocity(wheel4_speed)
