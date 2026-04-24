from controller import RangeFinder, Gyro, Accelerometer, Compass
class Sensors:
    def __init__(self, robot, timestep):
        self.timestep = timestep
        # 初始化激光雷达
        self.lidar_front = robot.getDevice('Sick LMS 291')
        self.lidar_front.enable(self.timestep)
        self.lidar_front.enablePointCloud()

        # 初始化轮式编码器
        self.encoder_left = robot.getDevice('middle_left_wheel_joint_sensor')
        self.encoder_right = robot.getDevice('middle_right_wheel_joint_sensor')
        self.encoder_left.enable(self.timestep)
        self.encoder_right.enable(self.timestep)

        # 初始化IMU
        self.gyro = robot.getDevice('gyro')
        self.gyro.enable(self.timestep)
        self.accelerometer = robot.getDevice('accelerometer')
        self.accelerometer.enable(self.timestep)
        self.compass = robot.getDevice('compass')
        self.compass.enable(self.timestep)
    
    def get_lidar_data(self):
        # 获取激光雷达距离数据
        lidar_data_front = self.lidar_front.getRangeImage()
        return lidar_data_front
    
    def get_lidar_point_cloud(self):
        # 获取激光雷达点云数据
        point_cloud_front = self.lidar_front.getPointCloud()
        return point_cloud_front
    
    def get_wheel_encoder_data(self):
        # 获取轮式编码器数据（返回左右轮的角度值）
        encoder_left_value = self.encoder_left.getValue()
        encoder_right_value = self.encoder_right.getValue()
        return encoder_left_value, encoder_right_value

    def get_imu_data(self):
        # 获取IMU数据：角速度、加速度、磁场方向
        gyro_values = self.gyro.getValues()
        accelerometer_values = self.accelerometer.getValues()
        compass_values = self.compass.getValues()
        return gyro_values, accelerometer_values, compass_values

    def get_gyro_data(self):
        # 获取陀螺仪数据（角速度）
        return self.gyro.getValues()

    def get_accelerometer_data(self):
        # 获取加速度计数据
        return self.accelerometer.getValues()

    def get_compass_data(self):
        # 获取电子罗盘数据（航向角）
        return self.compass.getValues()
    
    