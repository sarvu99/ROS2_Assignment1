import random
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
class PowerNode(Node):
    def __init__(self):
        super().__init__('power_node')
        self.declare_parameter('publish_hz', 2)
        self.publish_hz = self.get_parameter('publish_hz').get_parameter_value().double_value
        self.pub = self.create_publisher(Float32MultiArray, '/rover/power', 10)
        self.timer = self.create_timer(1/(self.publish_hz), self.tick)
        # 2 Hz for now
        self.battery = 100.0
        self.temperature = 20.0
    def tick(self):
        # todo: reduce battery by a small random amount, never below 0
        self.battery = max(self.battery-random.random(),0)

        # todo: change temperature by a random step of at most 0.5,and keep it between -20 and 80
        random_step = -0.5 + random.random()
        self.temperature = min(80,self.temperature+random_step) if (self.temperature+random_step > -20) else -20
        
        msg = Float32MultiArray()
        msg.data = [self.battery, self.temperature]
        self.pub.publish(msg)
        self.get_logger().info(f'battery={self.battery:.1f}% temp={self.temperature:.1f}C')

def main():
    rclpy.init()
    node = PowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()