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

        # 机械臂关节 (5-DOF) — 匹配 C API arm_init()
        self.arm_motors = []
        arm_motor_names = ['arm1', 'arm2', 'arm3', 'arm4', 'arm5']
        for name in arm_motor_names:
            motor = robot.getDevice(name)
            if motor is not None:
                motor.setPosition(0.0)
                motor.setVelocity(0.5)
            self.arm_motors.append(motor)
        # 设置初始姿态为 ARM_RESET 高度 + ARM_FRONT 朝向 (匹配 arm_init)
        self.arm_set_height(self.ARM_RESET)
        self.arm_set_orientation(self.ARM_FRONT)

        # 夹爪 — 匹配 C API gripper_init()
        self.finger_left = robot.getDevice('finger::left')
        if self.finger_left is not None:
            self.finger_left.setPosition(0.025)
            self.finger_left.setVelocity(0.03)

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

    # ==================================================================
    # 机械臂控制 (匹配 Webots C API: arm.h, arm.c)
    # ==================================================================

    # Height presets [arm2, arm3, arm4, arm5] (从 C API arm.c 精确拷贝)
    ARM_RESET              = [1.570, -2.635, 1.780, 0.0]
    ARM_FRONT_CARDBOARD_BOX = [0.0, -0.770, -1.210, 0.0]
    ARM_BACK_PLATE_LOW     = [0.920, 0.420, 1.780, 0.0]
    ARM_BACK_PLATE_HIGH    = [0.678, 0.682, 1.740, 0.0]
    ARM_FRONT_PLATE        = [-0.620, -0.980, -1.530, 0.0]
    ARM_FRONT_FLOOR        = [-0.970, -1.550, -0.610, 0.0]
    ARM_HANOI_PREPARE      = [-0.400, -1.200, -1.571, 1.571]

    # Orientation presets [arm1] (从 C API arm.c 精确拷贝)
    ARM_FRONT       = 0.0
    ARM_FRONT_RIGHT = 0.2
    ARM_FRONT_LEFT  = -0.2
    ARM_RIGHT       = 1.571
    ARM_LEFT        = -1.571
    ARM_BACK_RIGHT  = 2.949
    ARM_BACK_LEFT   = -2.949

    def arm_set_height(self, height):
        """设置机械臂高度，仅控制 arm2~arm5 (匹配 C API arm_set_height)
        参数: 字符串预设名 或 [arm2, arm3, arm4, arm5] 角度列表
        """
        presets = {
            'reset': self.ARM_RESET,
            'front_cardboard': self.ARM_FRONT_CARDBOARD_BOX,
            'back_plate_low': self.ARM_BACK_PLATE_LOW,
            'back_plate_high': self.ARM_BACK_PLATE_HIGH,
            'front_plate': self.ARM_FRONT_PLATE,
            'front_floor': self.ARM_FRONT_FLOOR,
            'hanoi_prepare': self.ARM_HANOI_PREPARE,
        }
        angles = presets[height.lower()] if isinstance(height, str) else height
        for i in range(4):
            motor = self.arm_motors[i + 1]
            if motor is not None and i < len(angles):
                motor.setPosition(angles[i])

    def arm_set_orientation(self, orientation):
        """设置机械臂朝向，仅控制 arm1 (匹配 C API arm_set_orientation)
        参数: 字符串预设名 或 arm1 角度值
        """
        presets = {
            'front': self.ARM_FRONT,
            'front_right': self.ARM_FRONT_RIGHT,
            'front_left': self.ARM_FRONT_LEFT,
            'right': self.ARM_RIGHT,
            'left': self.ARM_LEFT,
            'back_right': self.ARM_BACK_RIGHT,
            'back_left': self.ARM_BACK_LEFT,
        }
        angle = presets[orientation.lower()] if isinstance(orientation, str) else orientation
        if self.arm_motors[0] is not None:
            self.arm_motors[0].setPosition(angle)

    def arm_set_joints(self, joint_angles):
        """设置全部 5 个关节 [arm1, arm2, arm3, arm4, arm5] (弧度)"""
        for i, motor in enumerate(self.arm_motors):
            if motor is not None and i < len(joint_angles):
                motor.setPosition(joint_angles[i])

    def arm_reset(self):
        """复位机械臂 (匹配 C API: arm_set_height(RESET) + arm_set_orientation(FRONT))"""
        self.arm_set_height('reset')
        self.arm_set_orientation('front')

    # ==================================================================
    # 夹爪控制 (匹配 Webots C API: gripper.h, gripper.c)
    # ==================================================================

    def gripper_set_position(self, position):
        """设置夹爪开合位置: 0.0=闭合, 0.025=张开 (匹配 C API gripper_set_gap)"""
        pos = max(0.0, min(0.025, position))
        if self.finger_left is not None:
            self.finger_left.setPosition(pos)
            self.finger_left.setVelocity(0.03)

    def gripper_grip(self):
        """夹爪闭合 (匹配 C API: wb_motor_set_position(fingers, MIN_POS))"""
        self.gripper_set_position(0.0)

    def gripper_release(self):
        """夹爪张开 (匹配 C API: wb_motor_set_position(fingers, MAX_POS))"""
        self.gripper_set_position(0.025)
