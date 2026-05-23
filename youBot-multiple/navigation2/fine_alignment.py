import math
class AlignmentNavigator:
    def __init__(self, robot, sensors, motion_control):
        self.robot = robot
        self.sensors = sensors
        self.motion_control = motion_control

    def align_to(self, target_position, target_yaw):
        """对齐到目标位置 (x, y) 和方向 (yaw)"""
        current_pos = self.sensors.get_gps_values()
        current_yaw = self.sensors.get_compass_values()

        dx = target_position[0] - current_pos[0]
        dy = target_position[1] - current_pos[1]
        
        dyaw = target_yaw - current_yaw
        dyaw = math.atan2(math.sin(dyaw), math.cos(dyaw))
        
        # 先旋转对齐方向
        if abs(dyaw) > 0.01:
            wz = 0.2 if dyaw > 0 else -0.2
            self.motion_control.set_velocity_no_filter(0.0, 0.0, wz)
            return False

        # 方向对齐后，将全局位置误差转换到机器人局部坐标系
        cos_yaw = math.cos(current_yaw)
        sin_yaw = math.sin(current_yaw)
        local_dx = dx * cos_yaw + dy * sin_yaw
        local_dy = -dx * sin_yaw + dy * cos_yaw

        dist = math.hypot(dx, dy)
        if dist < 0.1:
            self.motion_control.reset_filter()
            return True

        # 在局部坐标系下用比例控制移动
        vx = max(-0.3, min(0.3, local_dx * 0.8))
        vy = max(-0.3, min(0.3, local_dy * 0.8))
        self.motion_control.set_velocity_no_filter(vx, vy, 0.0)
        return False
    
    # def align_to(self, target_position, target_yaw):
    #     """对齐到目标位置 (x, y) 和方向 (yaw)"""
    #     current_pos = self.sensors.get_gps_values()
    #     current_yaw = self.sensors.get_compass_values()

    #     dx = target_position[0] - current_pos[0]
    #     dy = target_position[1] - current_pos[1]
        
    #     dyaw = target_yaw - current_yaw
    #     dyaw = math.atan2(math.sin(dyaw), math.cos(dyaw))
    #     if abs(dyaw) > 0.01 and dyaw > 0:
    #         self.motion_control.set_velocity_no_filter(0.0, 0.0, 0.2)
    #     elif abs(dyaw) > 0.01 and dyaw < 0:
    #         self.motion_control.set_velocity_no_filter(0.0, 0.0, -0.2)
    #     else:
    #         # 简单的比例控制
    #         dist = (dx**2 + dy**2)**0.5
    #         if dist < 0.1:
    #             self.motion_control.reset_filter()
    #             return True # 到达目标
                
    #         # 设置速度，这里只是一个占位逻辑，需要更复杂的控制算法
    #         if abs(dx) > 0.1 and dist > 0.1:
    #             if dx > 0:
    #                 self.motion_control.set_velocity_no_filter(0.3, 0.0, 0.0)
    #             else:
    #                 self.motion_control.set_velocity_no_filter(-0.3, 0.0, 0.0)
    #         elif abs(dy) > 0.1:
    #             if dy > 0:
    #                 self.motion_control.set_velocity_no_filter(0.0, 0.3, 0.0)
    #             else:
    #                 self.motion_control.set_velocity_no_filter(0.0, -0.3, 0.0)
    #         return False