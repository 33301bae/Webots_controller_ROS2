class MotionControl:
    def __init__(self, robot, timestep):
        self.robot = robot
        self.timestep = timestep
        
        self.motor_wheel1 = robot.getDevice('wheel1')#右前轮
        self.motor_wheel2 = robot.getDevice('wheel2')#左前轮
        self.motor_wheel3 = robot.getDevice('wheel3')#右后轮
        self.motor_wheel4 = robot.getDevice('wheel4')#左后轮
        #设置电机模式与电机初始速度
        self.motor_wheel1.setPosition(float("inf"))
        self.motor_wheel1.setVelocity(0.0)
        self.motor_wheel2.setPosition(float("inf"))
        self.motor_wheel2.setVelocity(0.0)  
        self.motor_wheel3.setPosition(float("inf"))
        self.motor_wheel3.setVelocity(0.0)
        self.motor_wheel4.setPosition(float("inf"))
        self.motor_wheel4.setVelocity(0.0)
        

    def set_velocity(self, vx, vy, wz):
        """设置机器人速度
        vx: 前进/后退速度 (Forward/Backward)
        vy: 横向平移速度 (Lateral/Strafe)
        wz: 旋转角速度 (Angular)
        """
        # 麦克纳姆轮全向移动动力学分解 (适用于标准 KUKA youBot)
        # 现在定义：vy 正值为左移 (符合 ROS 标准)
        # 轮子顺序：1-右前, 2-左前, 3-右后, 4-左后
        v_wheel1 = vx + vy - wz
        v_wheel2 = vx - vy + wz
        v_wheel3 = vx - vy - wz
        v_wheel4 = vx + vy + wz

        # 限制速度在电机极限范围内
        max_speed = 14.8
        v_wheel1 = max(-max_speed, min(max_speed, v_wheel1))
        v_wheel2 = max(-max_speed, min(max_speed, v_wheel2))
        v_wheel3 = max(-max_speed, min(max_speed, v_wheel3))
        v_wheel4 = max(-max_speed, min(max_speed, v_wheel4))

        # 设置 4 个电机的速度
        self.motor_wheel1.setVelocity(v_wheel1)
        self.motor_wheel2.setVelocity(v_wheel2)
        self.motor_wheel3.setVelocity(v_wheel3)
        self.motor_wheel4.setVelocity(v_wheel4)

    def set_motion(self, wheel1_speed, wheel2_speed, wheel3_speed, wheel4_speed):
        """直接设置 4 个电机的速度"""
        self.motor_wheel1.setVelocity(wheel1_speed)
        self.motor_wheel2.setVelocity(wheel2_speed)
        self.motor_wheel3.setVelocity(wheel3_speed)
        self.motor_wheel4.setVelocity(wheel4_speed)
