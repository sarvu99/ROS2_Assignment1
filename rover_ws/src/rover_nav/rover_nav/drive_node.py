import random
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from mars_msgs.srv import SetMode

class DriveNode(Node):
    def __init__(self):
        super().__init__('drive_node')
        self.declare_parameter('max_speed',3.0)
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.max_speed  = self.get_parameter('max_speed').get_parameter_value().double_value
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub = self.create_subscription(String,'rover/health',self.health_status,latched)
        self.srv = self.create_service(SetMode,'rover/set_mode',self.handle_mode)
        self.current_twist = Twist()
        self.speed_scale = 1.0
        self.mode = "AUTO"
        self.health = "HEALTHY"
        self.publish_timer = self.create_timer(0.1, self.publish_velocity)
        self.update_timer = self.create_timer(3.0, self.update_velocity)
        self.update_velocity()

    def handle_mode(self, request, response):
        mode = request.mode.upper()
        if mode not in ('AUTO', 'HOLD', 'MISSION'):
            response.accepted = False
            response.reason = f'Invalid mode: {request.mode}'
            return response
        if mode == 'MISSION' and self.health in ('CRITICAL','OVERHEAT'):
            response.accepted = False
            response.reason = f'Refused MISSION: health is {self.health}'
            self.get_logger().warn(response.reason)
            return response

        if mode == 'MISSION':
            if self.pub is not None:
                self.pub.publish(Twist())          # best-effort stop
                self.destroy_publisher(self.pub)
                self.pub = None
        elif self.pub is None:
            self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.mode = mode
        response.accepted = True
        response.reason = f'Mode changed to {mode}'
        self.get_logger().info(response.reason)
        return response
    
    def health_status(self, msg):
        self.health = msg.data
        if self.health == "HEALTHY":
            self.speed_scale = 1.0
        elif self.health == "WARNING":
            self.speed_scale = 0.5
        elif self.health in ("CRITICAL", "OVERHEAT"):
            self.speed_scale = 0.0

    def publish_velocity(self):
        if self.pub is None:        # MISSION: we do not own /cmd_vel
            return
        self.pub.publish(self.current_twist)

    def update_velocity(self):
        speed = self.max_speed
        if self.mode == "MISSION":
            return
        if self.mode == "HOLD":
            self.current_twist.linear.x = 0.0
            self.current_twist.angular.z = 0.0
        elif self.mode == "AUTO":
            self.current_twist.linear.x = random.uniform(0.0, speed)*self.speed_scale
            self.current_twist.angular.z = random.uniform(-0.5, 0.5)*self.speed_scale
        

def main():
    
    rclpy.init()
    node = DriveNode()
    try: 
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()

