import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from mars_msgs.msg import RoverOdometry
import math


class OdomNode(Node):
    def __init__(self):
        super().__init__('odom_node')
        self.sub = self.create_subscription(Twist, '/cmd_vel',self.createmsg,10)
        self.pub = self.create_publisher(RoverOdometry, '/rover/odom', 10)

        self.x = 0.0
        self.y = 0.0
        self.heading = 0.0
        self.velocity = Twist()
        self.publish_timer = self.create_timer(1,self.publish_odometry)
        self.update_timer = self.create_timer(0.05,self.updateOdom)

    def createmsg(self,msg):
        self.velocity = msg
        if(msg.linear.x)>2.0:
            self.get_logger().warn(f"Speed Limit exceeded. Speed is {msg.linear.x:.2f}")

    def updateOdom(self):
        v = self.velocity.linear.x
        omega = self.velocity.angular.z
        
        self.x += v * math.cos(self.heading) * 0.05
        self.y += v * math.sin(self.heading) * 0.05

        self.heading = math.atan2(math.sin(self.heading), math.cos(self.heading))

    def publish_odometry(self):
        msg = RoverOdometry()
        
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
    
        msg.rover_id = 1
        msg.x = self.x
        msg.y = self.y
        msg.heading = self.heading
        msg.velocity = self.velocity
        
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = OdomNode()
    try: 
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
        
