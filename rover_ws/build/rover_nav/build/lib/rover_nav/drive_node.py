import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class DriveNode(Node):
    def __init__(self):
        super().__init__('drive_node')
        self.declare_parameter('max_speed',3)
        self.max_speed  = self.get_parameter('max_speed').get_parameter_value().double_value
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.current_twist = Twist()
        self.publish_timer = self.create_timer(0.1, self.publish_velocity)
        self.update_timer = self.create_timer(3.0, self.update_velocity)
        self.update_velocity()

    def publish_velocity(self):
        self.pub.publish(self.current_twist)

    def update_velocity(self):
        self.current_twist.linear.x = random.uniform(0.0, self.max_speed)
        self.current_twist.angular.z = random.uniform(-0.5, 0.5)

def main():
    
    rclpy.init()
    node = DriveNode()
    try: 
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

