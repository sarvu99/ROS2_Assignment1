import random
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String

class MonitorNode(Node):
    def __init__(self):
        super().__init__('monitor_node')
        self.battery = 0
        self.temperature = 0
        self.status = "UNKNOWN"

        self.sub1 = self.create_subscription(Float32MultiArray, '/rover/power', self.report1, 10)
        self.sub2 = self.create_subscription(String, '/rover/health', self.report2, 10)
        
        
    
    def report1(self, msg):
        self.battery, self.temperature = msg.data[0], msg.data[1]
        self.printing()
        
    def report2(self,msg):
        self.status = msg.data
        self.printing()

    def printing(self):
        self.get_logger().info(f'[ROVER] battery : {self.battery:.1f} % | temperature : {self.temperature:.1f} C | Status : {self.status}')
    
def main():
    rclpy.init()
    node = MonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()