import os
import sys
import rclpy
from rclpy.node import Node
from controller import Robot

from sensor import Sensors
from motion_control import MotionControl

class WebotsRemoteController(Node):
    def __init__(self):
        super().__init__('webots_remote_controller')
        
        self.robot_name = self.declare_parameter('robot_name', 'youBot').value
        self.windows_ip = self.declare_parameter('windows_ip', '192.168.50.1').value
        self.port = self.declare_parameter('port', 1234).value

        os.environ['WEBOTS_CONTROLLER_URL'] = f'tcp://{self.windows_ip}:{self.port}/{self.robot_name}'
        
        self.get_logger().info(f'正在连接到远程 Webots: {os.environ["WEBOTS_CONTROLLER_URL"]}')

        try:
            self.robot = Robot()
            self.timestep = int(self.robot.getBasicTimeStep())
            self.get_logger().info(f'成功连接到机器人: {self.robot_name}')

            self.motion_control = MotionControl(self.robot, self.timestep)
            self.sensors = Sensors(self.robot, self.timestep)
            
            self.create_timer(self.timestep / 1000.0, self.simulation_step)
        except Exception as e:
            self.get_logger().error(f'无法连接到 Webots: {str(e)}')
            sys.exit(1)

    def simulation_step(self):
        if self.robot.step(self.timestep) == -1:
            self.get_logger().info('仿真结束')
            sys.exit(0)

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
