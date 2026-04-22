from controller import Robot, Keyboard

# 物理参数与速度限制常量（与原C代码完全一致）
WHEEL_RADIUS = 0.0625
SPEED_MAX = 0.95
SPEED_MIN = -0.3
ANGULAR_SPEED_MAX = 0.3
ANGULAR_SPEED_MIN = -0.3
SPEED_INCREMENT = 0.05
ANGULAR_SPEED_INCREMENT = 0.05
DISTANCE_TO_CENTER = 0.2226

class MotionControl:
    def __init__(self, robot, timestep):
        self.robot = robot
        self.timestep = timestep
        
        # 获取左右驱动轮电机
        self.motor_left_wheel = self.robot.getDevice("middle_left_wheel_joint")
        self.motor_right_wheel = self.robot.getDevice("middle_right_wheel_joint")
        
        # 设置电机为速度控制模式（位置设为无穷大）
        self.motor_left_wheel.setPosition(float('inf'))
        self.motor_right_wheel.setPosition(float('inf'))
        # 初始速度归零
        self.motor_left_wheel.setVelocity(0.0)
        self.motor_right_wheel.setVelocity(0.0)
        
        # 目标速度：线速度(前后)、角速度(转向)
        self.target_speed = 0.0
        self.target_omega = 0.0
        
        # 启用键盘控制
        self.keyboard = Keyboard()
        self.keyboard.enable(self.timestep)
        
        # 打印控制提示
        print("To move the Mir100 with your keyboard, click first inside the simulation window and press:")
        print("  vx   : ↑/↓ ")
        print("  ω    : ←/→ ")
        print("  Reset: Space bar ")
        
    def handle_keyboard_input(self):
        key = self.keyboard.getKey()
        is_key_valid = True
        
        # 键盘按键处理
        if key == Keyboard.UP:
            self.target_speed += SPEED_INCREMENT
            self.target_speed = SPEED_MAX if self.target_speed > SPEED_MAX else self.target_speed
        elif key == Keyboard.DOWN:
            self.target_speed -= SPEED_INCREMENT
            self.target_speed = SPEED_MIN if self.target_speed < SPEED_MIN else self.target_speed
        elif key == Keyboard.LEFT:
            self.target_omega += ANGULAR_SPEED_INCREMENT
            self.target_omega = ANGULAR_SPEED_MAX if self.target_omega > ANGULAR_SPEED_MAX else self.target_omega
        elif key == Keyboard.RIGHT:
            self.target_omega -= ANGULAR_SPEED_INCREMENT
            self.target_omega = ANGULAR_SPEED_MIN if self.target_omega < ANGULAR_SPEED_MIN else self.target_omega
        elif key == ord(' '):  # 空格键复位
            self.target_speed = 0.0
            self.target_omega = 0.0
        else:
            is_key_valid = False
            
        return is_key_valid
        
    def update_motor_velocity(self):
        # 差速运动学公式：计算左右轮转速（与原C代码完全一致）
        left_vel = (self.target_speed - self.target_omega * DISTANCE_TO_CENTER) / WHEEL_RADIUS
        right_vel = (self.target_speed + self.target_omega * DISTANCE_TO_CENTER) / WHEEL_RADIUS
        
        self.motor_left_wheel.setVelocity(left_vel)
        self.motor_right_wheel.setVelocity(right_vel)
        
        return left_vel, right_vel
        
    def get_current_speed(self):
        return self.target_speed, self.target_omega