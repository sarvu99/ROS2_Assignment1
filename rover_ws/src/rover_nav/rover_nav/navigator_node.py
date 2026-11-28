import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Float32MultiArray
from mars_msgs.msg import RoverOdometry
from mars_msgs.action import DriveTo


class NavigatorNode(Node):
    def __init__(self):
        super().__init__('navigator_node')
        cb = ReentrantCallbackGroup()
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub_odom = self.create_subscription(RoverOdometry, 'rover/odom', self.on_odom, 10)
        self.sub_health = self.create_subscription(String, 'rover/health', self.on_health, latched)
        self.sub_power = self.create_subscription(Float32MultiArray, 'rover/power', self.on_power, 10)
        
        self.action_server = ActionServer(
            self,
            DriveTo,
            'rover/drive_to',
            execute_callback=self.execute,
            goal_callback=self.on_goal,
            cancel_callback=self.on_cancel,   
            callback_group=cb
        )
        self.busy = False
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_heading = 0.0
        self.health = "HEALTHY"
        self.battery_pct = 100.0
        self.current_mode = "AUTO"  

    def on_odom(self, msg):
        self.current_x = msg.x
        self.current_y = msg.y
        self.current_heading = msg.heading

    def on_health(self, msg):
        self.health = msg.data

    def on_power(self, msg):
        self.battery_pct = msg.data[0]

    def mission_mode(self):
        return self.count_publishers('cmd_vel') <= 1 #I am also publisher

    def on_cancel(self, goal_handle):
        return CancelResponse.ACCEPT

    def on_goal(self, goal_request):
        
        t0 = time.monotonic()
        while not self.mission_mode() and time.monotonic() - t0 < 1.0:
            time.sleep(0.05)
        if not self.mission_mode():
            self.get_logger().warn('Goal refused: mode is not MISSION')
            return GoalResponse.REJECT
        if self.busy:
            self.get_logger().warn('Goal refused: another goal is running')
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def stop(self):
        self.pub_cmd.publish(Twist())

    def execute(self, goal_handle):
        self.get_logger().info('Executing DriveTo goal...')
        start_battery = self.battery_pct
        target_x = goal_handle.request.x
        target_y = goal_handle.request.y
        tol = goal_handle.request.tolerance

        feedback_msg = DriveTo.Feedback()
        last_feedback = 0.0

        try:
            while rclpy.ok():
                dx = target_x - self.current_x
                dy = target_y - self.current_y
                dist = math.hypot(dx, dy)

                if goal_handle.is_cancel_requested:
                    self.stop()
                    goal_handle.canceled()
                    result = DriveTo.Result()
                    result.reached = False
                    result.final_error = dist
                    result.battery_used = start_battery - self.battery_pct
                    return result

                if self.health in ("CRITICAL", "OVERHEAT") or not self.mission_mode():
                    self.stop()
                    goal_handle.abort()
                    result = DriveTo.Result()
                    result.reached = False
                    result.final_error = dist
                    result.battery_used = start_battery - self.battery_pct
                    return result

                if dist <= tol:
                    self.stop()
                    goal_handle.succeed()
                    result = DriveTo.Result()
                    result.reached = True
                    result.final_error = dist
                    result.battery_used = start_battery - self.battery_pct
                    return result

                target_angle = math.atan2(dy, dx)
                angle_error = math.atan2(
                    math.sin(target_angle - self.current_heading),
                    math.cos(target_angle - self.current_heading)
                )

                cmd = Twist()
                if abs(angle_error) > 0.15:
                    cmd.angular.z = 0.5 if angle_error > 0 else -0.5
                else:
                    cmd.linear.x = min(1.0, dist)
                    cmd.angular.z = 0.5 * angle_error
                self.pub_cmd.publish(cmd)

                now = time.monotonic()
                if now - last_feedback >= 0.5:      # feedback twice a second
                    feedback_msg.distance_remaining = dist
                    feedback_msg.battery_pct = self.battery_pct
                    goal_handle.publish_feedback(feedback_msg)
                    last_feedback = now

                time.sleep(0.1)                     # 10 Hz control loop

            self.stop()
            goal_handle.abort()
            result = DriveTo.Result()
            result.reached = False
            result.final_error = math.hypot(target_x - self.current_x, target_y - self.current_y)
            result.battery_used = start_battery - self.battery_pct
            return result
        finally:
            self.busy = False

def main():
    rclpy.init()
    node = NavigatorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()