"""
AMR Executor — receives navigation goals and drives AMR to target.

Uses Nav2 NavigateToPose action for path planning and execution.
Falls back to simple proportional controller if Nav2 is not available.
Reports task completion/failure to FMS.
"""
import json
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry

# Try importing Nav2 action - graceful fallback if not available
try:
    from nav2_msgs.action import NavigateToPose
    HAS_NAV2 = True
except ImportError:
    HAS_NAV2 = False


class AmrExecutor(Node):
    def __init__(self):
        super().__init__('amr_executor')

        self.declare_parameter('amr_name', 'amr1')
        self.amr_name = self.get_parameter('amr_name').value

        # State
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.current_task = None
        self.goal_x = 0.0
        self.goal_y = 0.0
        self.goal_yaw = 0.0
        self.navigating = False

        # Safety limits (from SR requirements)
        self.max_linear = 0.5   # m/s (conservative for demo track)
        self.max_angular = 0.5  # rad/s (SR-TR: ≤0.5)

        # Subscriptions
        self.create_subscription(
            String, f'/{self.amr_name}/nav_goal', self._on_nav_goal, 10)
        self.create_subscription(
            Odometry, f'/{self.amr_name}/odom', self._on_odom, 10)

        # Publishers
        self.cmd_pub = self.create_publisher(
            Twist, f'/{self.amr_name}/cmd_vel', 10)
        self.status_pub = self.create_publisher(
            String, '/fms/task_status', 10)

        # Nav2 action client (if available)
        if HAS_NAV2:
            self.nav_client = ActionClient(
                self, NavigateToPose, f'/{self.amr_name}/navigate_to_pose')
            self.get_logger().info(f'{self.amr_name}: Nav2 action client ready')
        else:
            self.nav_client = None
            self.get_logger().warn(f'{self.amr_name}: Nav2 not available, using simple controller')

        # Simple controller timer (fallback)
        self.control_timer = self.create_timer(0.1, self._control_loop)

        self.get_logger().info(f'AMR Executor [{self.amr_name}] initialized')

    def _on_odom(self, msg: Odometry):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        # Extract yaw from quaternion
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny, cosy)

    def _on_nav_goal(self, msg: String):
        try:
            goal = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        self.current_task = goal.get('task_id', 'unknown')
        self.goal_x = goal.get('goal_x', 0.0)
        self.goal_y = goal.get('goal_y', 0.0)
        self.goal_yaw = goal.get('goal_yaw', 0.0)

        self.get_logger().info(
            f'{self.amr_name}: Nav goal received — task={self.current_task} '
            f'target=({self.goal_x:.2f}, {self.goal_y:.2f})')

        if self.nav_client and HAS_NAV2:
            self._send_nav2_goal()
        else:
            self.navigating = True

    def _send_nav2_goal(self):
        """Send goal via Nav2 NavigateToPose action."""
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn('Nav2 server not ready, falling back to simple controller')
            self.navigating = True
            return

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = self.goal_x
        goal.pose.pose.position.y = self.goal_y

        # Quaternion from yaw
        goal.pose.pose.orientation.z = math.sin(self.goal_yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(self.goal_yaw / 2.0)

        self.nav_client.send_goal_async(
            goal, feedback_callback=self._nav_feedback
        ).add_done_callback(self._nav_goal_response)

    def _nav_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Nav2 goal rejected, falling back to simple controller')
            self.navigating = True
            return
        goal_handle.get_result_async().add_done_callback(self._nav_result)

    def _nav_feedback(self, feedback_msg):
        pass  # Could publish progress updates

    def _nav_result(self, future):
        result = future.result()
        if result.status == 4:  # SUCCEEDED
            self._report_completed()
        else:
            self.get_logger().warn(f'Nav2 failed with status {result.status}')
            self._report_failed('Navigation failed')

    def _control_loop(self):
        """Simple proportional controller (fallback when Nav2 is not available)."""
        if not self.navigating or self.current_task is None:
            return

        dx = self.goal_x - self.current_x
        dy = self.goal_y - self.current_y
        dist = math.sqrt(dx * dx + dy * dy)

        # Goal reached check (±5cm as per SR requirement)
        if dist < 0.05:
            self.navigating = False
            cmd = Twist()
            self.cmd_pub.publish(cmd)  # stop
            self._report_completed()
            return

        # Compute desired heading
        desired_yaw = math.atan2(dy, dx)
        yaw_error = desired_yaw - self.current_yaw

        # Normalize to [-pi, pi]
        while yaw_error > math.pi:
            yaw_error -= 2 * math.pi
        while yaw_error < -math.pi:
            yaw_error += 2 * math.pi

        cmd = Twist()

        # Turn first if heading error is large
        if abs(yaw_error) > 0.3:
            cmd.angular.z = max(-self.max_angular,
                                min(self.max_angular, yaw_error * 2.0))
        else:
            # Move forward with heading correction
            speed = min(self.max_linear, dist * 1.5)
            cmd.linear.x = speed
            cmd.angular.z = max(-self.max_angular,
                                min(self.max_angular, yaw_error * 3.0))

        self.cmd_pub.publish(cmd)

    def _report_completed(self):
        self.get_logger().info(
            f'{self.amr_name}: Task {self.current_task} COMPLETED')
        msg = String()
        msg.data = json.dumps({
            'task_id': self.current_task,
            'amr': self.amr_name,
            'status': 'completed',
            'x': round(self.current_x, 3),
            'y': round(self.current_y, 3),
        })
        self.status_pub.publish(msg)
        self.current_task = None

    def _report_failed(self, reason: str):
        self.get_logger().error(
            f'{self.amr_name}: Task {self.current_task} FAILED — {reason}')
        msg = String()
        msg.data = json.dumps({
            'task_id': self.current_task,
            'amr': self.amr_name,
            'status': 'failed',
            'reason': reason,
        })
        self.status_pub.publish(msg)
        self.current_task = None
        self.navigating = False


def main(args=None):
    rclpy.init(args=args)
    node = AmrExecutor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
