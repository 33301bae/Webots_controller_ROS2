from controller import GPS, Compass, Camera, Lidar, InertialUnit, Gyro, Accelerometer, PositionSensor

class Sensors:
    def __init__(self, robot, timestep):
        self.timestep = timestep
        # 获取GPS
        self.gps = robot.getDevice('gps')
        self.gps.enable(timestep)

        self.lidar = robot.getDevice('lidar')
        self.lidar.enable(timestep)

        # 获取InertialUnit
        self.inertial_unit = robot.getDevice('inertial unit')
        if self.inertial_unit:
            self.inertial_unit.enable(timestep)
        # 获取陀螺仪
        self.gyro = robot.getDevice('gyro')
        if self.gyro:
            self.gyro.enable(timestep)
        # 获取加速度计
        self.accelerometer = robot.getDevice('accelerometer')
        if self.accelerometer:
            self.accelerometer.enable(timestep)

        # 获取四个电机
        wheels = [
            robot.getDevice("wheel1"),
            robot.getDevice("wheel2"),
            robot.getDevice("wheel3"),
            robot.getDevice("wheel4")
        ]

        # 获取并启用每个电机的编码器
        self.encoders = []
        for wheel in wheels:
            encoder = wheel.getPositionSensor()
            encoder.enable(self.timestep)
            self.encoders.append(encoder)
    
    def get_encoder_values(self):
        """获取四个编码器的当前值"""
        return [encoder.getValue() for encoder in self.encoders]
    
    def getIMU(self):
        return self.inertial_unit.getRollPitchYaw(), self.gyro.getValues(), self.accelerometer.getValues()
    
    def get_lidar_values(self):
        """获取激光雷达数据"""
        return self.lidar.getRangeImage()
    
    def get_lidar_info(self):
        """获取激光雷达信息"""
        return {
            'fov': self.lidar.getFov(),
            'horizontal_resolution': self.lidar.getHorizontalResolution(),
            'min_range': self.lidar.getMinRange(),
            'max_range': self.lidar.getMaxRange()
        }
    