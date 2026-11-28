import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from mars_msgs.srv import SetMode
from mars_msgs.action import DriveTo


class MissionClient(Node):
    def __init__(self):
        super().__init__('mission_client')
        # shelter for R = 292 : (292%13 - 6, 292%11 - 5) = (0, 1)
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 1.0)
        self.declare_parameter('tolerance', 0.3)
        self.x = self.get_parameter('x').get_parameter_value().double_value
        self.y = self.get_parameter('y').get_parameter_value().double_value
        self.tolerance = self.get_parameter('tolerance').get_parameter_value().double_value

        self.cli = self.create_client(SetMode, 'rover/set_mode')
        self.action_client = ActionClient(self, DriveTo, 'rover/drive_to')
        self.goal_handle = None
        self.done = False

    def set_mission_mode(self):
        if not self.cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('rover/set_mode is not available')
            return False
        req = SetMode.Request()
        req.mode = 'MISSION'
        future = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()
        self.get_logger().info(f'set_mode: accepted={res.accepted} ({res.reason})')
        return res.accepted

    def send_goal(self):
        if not self.action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('rover/drive_to is not available')
            return False
        goal = DriveTo.Goal()
        goal.x = self.x
        goal.y = self.y
        goal.tolerance = self.tolerance
        self.get_logger().info(f'Going to ({self.x}, {self.y}) with tolerance {self.tolerance} m')
        future = self.action_client.send_goal_async(goal, feedback_callback=self.on_feedback)
        future.add_done_callback(self.on_goal_response)
        return True

    def on_goal_response(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().error('Goal rejected (is the mode MISSION?)')
            self.done = True
            return
        self.get_logger().info('Goal accepted')
        self.goal_handle.get_result_async().add_done_callback(self.on_result)

    def on_feedback(self, msg):
        fb = msg.feedback
        self.get_logger().info(
            f'distance remaining = {fb.distance_remaining:.2f} m | battery = {fb.battery_pct:.1f}%')

    def on_result(self, future):
        status = future.result().status      
        res = future.result().result
        self.get_logger().info(
            f'Finished (status {status}): reached={res.reached} '
            f'final_error={res.final_error:.2f} m battery_used={res.battery_used:.2f}%')
        self.done = True

    def cancel_goal(self):
        if self.goal_handle is None or self.done:
            return
        self.get_logger().info('Ctrl+C: cancelling the goal...')
        future = self.goal_handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        t0 = time.monotonic()
        while not self.done and time.monotonic() - t0 < 3.0:   # wait for the final result
            rclpy.spin_once(self, timeout_sec=0.1)


def main():
    # keep Ctrl+C as a normal KeyboardInterrupt, so we can still cancel before shutting down
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = MissionClient()
    try:
        if node.set_mission_mode() and node.send_goal():
            while rclpy.ok() and not node.done:
                rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.cancel_goal()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()