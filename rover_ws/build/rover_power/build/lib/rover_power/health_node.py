import random
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String

class HealthNode(Node):
    def __init__(self):
        super().__init__('health_node')
        self.sub = self.create_subscription(Float32MultiArray, '/rover/power', self.on_power, 10)
        self.pub = self.create_publisher(String, '/rover/health', 10)
        
    
    def on_power(self, msg):
        battery, temperature = msg.data[0], msg.data[1]
        if(temperature>70):
            status = "OVERHEAT"
        elif(battery>40):
            status = "HEALTHY"
        elif(battery > 15):
            status = "WARNING"
        else:
            status = "CRITICAL"
        msg1 = String()
        msg1.data = status
        self.pub.publish(msg1)
        self.get_logger().info(f'Status : {status}')
    
def main():
    rclpy.init()
    node = HealthNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()