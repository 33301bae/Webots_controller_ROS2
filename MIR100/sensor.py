from controller import RangeFinder
class Sensors:
    def __init__(self, robot, timestep):
        self.timestep = timestep
        # 初始化激光雷达
        self.lidar_front = robot.getDevice('Sick LMS 291')
        self.lidar_front.enable(self.timestep)
        self.lidar_front.enablePointCloud()

        self.lidar_back = robot.getDevice('Sick LMS 291(1)')
        self.lidar_back.enable(self.timestep)
        self.lidar_back.enablePointCloud()
    
    def get_lidar_data(self):
        # 获取激光雷达距离数据
        lidar_data_front = self.lidar_front.getRangeImage()
        lidar_data_back = self.lidar_back.getRangeImage()
        return lidar_data_front, lidar_data_back
    
    def get_lidar_point_cloud(self):
        # 获取激光雷达点云数据
        point_cloud_front = self.lidar_front.getPointCloud()
        point_cloud_back = self.lidar_back.getPointCloud()
        return point_cloud_front, point_cloud_back 
    
    