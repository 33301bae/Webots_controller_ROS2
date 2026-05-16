import math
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
        """获取四个编码器的当前值，过滤无效值（如未就绪或NaN）
        return [encoder.getValue() for encoder in self.encoders]
        
        返回:
            list: 包含4个有效编码器值的列表，无效值会被替换为0.0
        """
        values = []
        for i, encoder in enumerate(self.encoders):
            value = encoder.getValue()
            # 检查是否有效（非None、非NaN、非无穷大）
            if value is not None and math.isfinite(value):
                values.append(value)
            else:
                values.append(0.0)
        return values
    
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

    def get_gps_values(self):
        """获取 GPS 坐标 [x, y, z] (Webots 世界坐标系)"""
        return self.gps.getValues()

    def get_compass_values(self):
        """获取朝向角 yaw (rad)，用 IMU 替代指南针"""
        imu_vals = self.inertial_unit.getRollPitchYaw()
        return imu_vals[2] if imu_vals else 0.0
