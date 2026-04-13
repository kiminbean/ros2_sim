"""
Scenario Runner — orchestrates the full SmartCast casting factory demo.

Directly commands AMRs and cobots at each stage for visible motion in RViz.
8-stage production cycle with actual robot movement.
"""
import json
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float64MultiArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


# Waypoints for AMR navigation (2m x 1m demo track)
WAYPOINTS = {
    'melting': (0.20, 0.40),
    'mold': (0.42, 0.40),
    'pouring': (0.65, 0.40),
    'cooling': (0.90, 0.40),
    'demolding': (1.15, 0.40),
    'inspection': (1.40, 0.40),
    'storage': (1.65, 0.70),
    'defect_bin': (1.85, 0.70),
    'home_amr1': (0.20, 0.50),
    'home_amr2': (0.50, 0.50),
    'home_amr3': (0.08, 0.85),
}

# Cobot joint configurations (6 joints, radians)
COBOT_POSES = {
    'home': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    'pour_ready': [0.0, -0.5, 0.8, 0.0, -0.3, 0.0],
    'pour_tilt': [0.0, -0.8, 1.2, 0.0, -0.4, 1.2],
    'demold_reach': [0.0, -0.7, 1.2, 0.0, -0.5, 0.0],
    'demold_lift': [0.0, -0.3, 0.5, 0.0, -0.2, 0.0],
    'demold_place': [1.57, -0.5, 0.8, 0.0, -0.3, 0.0],
}

# Production stages with AMR/cobot actions
STAGES = [
    {'name': 'melting', 'label': '용해 (Melting)', 'duration': 4.0,
     'amr': ('amr3', 'home_amr3', 'melting'),  # AMR3: 원재료 → 용해로 이송
     'cobot': None},
    {'name': 'molding', 'label': '주형 제작 (Molding)', 'duration': 3.0,
     'amr': ('amr3', 'melting', 'mold'),  # AMR3: 용해 → 주형 이송
     'cobot': None},
    {'name': 'pouring', 'label': '주탕 (Pouring)', 'duration': 6.0,
     'amr': ('amr1', 'home_amr1', 'pouring'),  # AMR1: 주형 → 주탕 구역
     'cobot': ('mfg', ['pour_ready', 'pour_tilt', 'pour_ready', 'home'])},
    {'name': 'cooling', 'label': '냉각 (Cooling)', 'duration': 5.0,
     'amr': ('amr1', 'pouring', 'cooling'),  # AMR1: 주탕 → 냉각 이송
     'cobot': None},
    {'name': 'demolding', 'label': '탈형 (Demolding)', 'duration': 6.0,
     'amr': ('amr2', 'home_amr2', 'demolding'),  # AMR2: 냉각 → 탈형 구역
     'cobot': ('stk', ['demold_reach', 'demold_lift', 'demold_place', 'home'])},
    {'name': 'inspection', 'label': '검사 (Inspection)', 'duration': 4.0,
     'amr': ('amr3', 'mold', 'inspection'),  # AMR3: 탈형 → 검사 이송
     'cobot': None},
    {'name': 'classification', 'label': '분류 (Classification)', 'duration': 3.0,
     'amr': ('amr1', 'cooling', 'inspection'),  # AMR1: 복귀 이동
     'cobot': None},
    {'name': 'storage', 'label': '적재/출고 (Storage)', 'duration': 5.0,
     'amr': ('amr2', 'demolding', 'storage'),  # AMR2: 검사 → 적재 이송
     'cobot': None},
]


class ScenarioRunner(Node):
    def __init__(self):
        super().__init__('scenario_runner')

        # AMR cmd_vel publishers
        self.amr_cmd_pubs = {}
        self.amr_positions = {}
        self.amr_yaws = {}
        for amr in ['amr1', 'amr2', 'amr3']:
            self.amr_cmd_pubs[amr] = self.create_publisher(
                Twist, f'/{amr}/cmd_vel', 10)
            self.amr_positions[amr] = (0.0, 0.0)
            self.amr_yaws[amr] = 0.0
            self.create_subscription(
                Odometry, f'/{amr}/odom', self._make_odom_cb(amr), 10)

        # Cobot joint command publishers
        self.cobot_cmd_pubs = {
            'mfg': self.create_publisher(Float64MultiArray, '/mfg_joint_cmd', 10),
            'stk': self.create_publisher(Float64MultiArray, '/stk_joint_cmd', 10),
        }

        # Progress publisher
        self.progress_pub = self.create_publisher(String, '/fms/scenario_progress', 10)

        # State
        self.stage_idx = -1
        self.running = False
        self.order_id = 'ORD-DEMO-001'
        self.nav_target = None  # (amr_name, goal_x, goal_y)
        self.cobot_sequence = None  # (cobot_name, [poses], current_idx)
        self.stage_timer = None
        self.nav_timer = None
        self.cobot_timer = None
        self._next_order_timer = None

        # Safety limits
        self.max_linear = 0.3
        self.max_angular = 0.5

        # Auto-start
        self.declare_parameter('start_delay', 10.0)
        delay = self.get_parameter('start_delay').value
        self._auto_timer = self.create_timer(delay, self._auto_start)
        self.get_logger().info(f'Scenario Runner ready — auto-start in {delay}s')

    def _auto_start(self):
        self._auto_timer.cancel()
        self._auto_timer = None
        if not self.running:
            self.start_demo()

    def _make_odom_cb(self, amr):
        def cb(msg: Odometry):
            self.amr_positions[amr] = (
                msg.pose.pose.position.x,
                msg.pose.pose.position.y)
            q = msg.pose.pose.orientation
            self.amr_yaws[amr] = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return cb

    def start_demo(self):
        if self.running:
            return
        self.running = True
        self.stage_idx = -1
        self.get_logger().info('=' * 50)
        self.get_logger().info(f'  SmartCast Demo — Order {self.order_id}')
        self.get_logger().info('=' * 50)
        self._next_stage()

    def _next_stage(self):
        self.stage_idx += 1
        if self.stage_idx >= len(STAGES):
            self._demo_complete()
            return

        stage = STAGES[self.stage_idx]
        self.get_logger().info('')
        self.get_logger().info(
            f'▶ Stage {self.stage_idx + 1}/{len(STAGES)}: {stage["label"]}')

        # Publish progress
        msg = String()
        msg.data = json.dumps({
            'order_id': self.order_id,
            'stage': stage['name'],
            'stage_label': stage['label'],
            'index': self.stage_idx,
            'total': len(STAGES),
        })
        self.progress_pub.publish(msg)

        # Start AMR navigation if needed
        if stage['amr']:
            amr_name, from_wp, to_wp = stage['amr']
            goal = WAYPOINTS[to_wp]
            self.get_logger().info(
                f'  AMR [{amr_name}] navigating to {to_wp} ({goal[0]:.2f}, {goal[1]:.2f})')
            self.nav_target = (amr_name, goal[0], goal[1])
            if self.nav_timer:
                self.nav_timer.cancel()
            self.nav_timer = self.create_timer(0.1, self._navigate_tick)

        # Start cobot action if needed
        if stage['cobot']:
            cobot_name, poses = stage['cobot']
            self.get_logger().info(f'  Cobot [{cobot_name}] executing action sequence')
            self.cobot_sequence = (cobot_name, poses, 0)
            if self.cobot_timer:
                self.cobot_timer.cancel()
            self.cobot_timer = self.create_timer(1.5, self._cobot_tick)

        # Stage duration timer (fallback if no AMR/cobot or they finish early)
        if self.stage_timer:
            self.stage_timer.cancel()
        self.stage_timer = self.create_timer(stage['duration'], self._stage_done)

    def _navigate_tick(self):
        """Simple proportional controller — move AMR toward goal."""
        if not self.nav_target:
            return

        amr, gx, gy = self.nav_target
        cx, cy = self.amr_positions[amr]
        cyaw = self.amr_yaws[amr]

        dx = gx - cx
        dy = gy - cy
        dist = math.sqrt(dx * dx + dy * dy)

        cmd = Twist()

        if dist < 0.05:  # Goal reached (±5cm)
            self.amr_cmd_pubs[amr].publish(cmd)  # stop
            self.get_logger().info(
                f'  AMR [{amr}] arrived at ({cx:.2f}, {cy:.2f})')
            self.nav_target = None
            if self.nav_timer:
                self.nav_timer.cancel()
                self.nav_timer = None
            return

        desired_yaw = math.atan2(dy, dx)
        yaw_err = desired_yaw - cyaw
        while yaw_err > math.pi:
            yaw_err -= 2 * math.pi
        while yaw_err < -math.pi:
            yaw_err += 2 * math.pi

        if abs(yaw_err) > 0.3:
            # Turn first
            cmd.angular.z = max(-self.max_angular,
                                min(self.max_angular, yaw_err * 2.0))
        else:
            # Move forward
            cmd.linear.x = min(self.max_linear, dist * 1.5)
            cmd.angular.z = max(-self.max_angular,
                                min(self.max_angular, yaw_err * 3.0))

        self.amr_cmd_pubs[amr].publish(cmd)

    def _cobot_tick(self):
        """Step through cobot joint poses."""
        if not self.cobot_sequence:
            return

        cobot, poses, idx = self.cobot_sequence
        if idx >= len(poses):
            self.get_logger().info(f'  Cobot [{cobot}] action complete')
            self.cobot_sequence = None
            if self.cobot_timer:
                self.cobot_timer.cancel()
                self.cobot_timer = None
            return

        pose_name = poses[idx]
        joints = COBOT_POSES.get(pose_name, COBOT_POSES['home'])
        msg = Float64MultiArray()
        msg.data = joints
        self.cobot_cmd_pubs[cobot].publish(msg)
        self.get_logger().info(
            f'  Cobot [{cobot}] → {pose_name}')
        self.cobot_sequence = (cobot, poses, idx + 1)

    def _stage_done(self):
        if self.stage_timer:
            self.stage_timer.cancel()
            self.stage_timer = None

        # Stop any active navigation
        if self.nav_target:
            amr = self.nav_target[0]
            self.amr_cmd_pubs[amr].publish(Twist())
            self.nav_target = None
            if self.nav_timer:
                self.nav_timer.cancel()
                self.nav_timer = None

        stage = STAGES[self.stage_idx]
        self.get_logger().info(f'  ✓ {stage["label"]} completed')
        self._next_stage()

    def _demo_complete(self):
        self.running = False
        self.get_logger().info('')
        self.get_logger().info('=' * 50)
        self.get_logger().info(f'  Demo COMPLETE — {self.order_id}')
        self.get_logger().info('=' * 50)

        # Next order after 10s
        if self._next_order_timer:
            self._next_order_timer.cancel()
        self._next_order_timer = self.create_timer(10.0, self._next_order)

    def _next_order(self):
        if self._next_order_timer:
            self._next_order_timer.cancel()
            self._next_order_timer = None
        if self.running:
            return
        num = int(self.order_id.split('-')[-1]) + 1
        self.order_id = f'ORD-DEMO-{num:03d}'
        self.get_logger().info(f'Starting next order: {self.order_id}')
        self.start_demo()


def main(args=None):
    rclpy.init(args=args)
    node = ScenarioRunner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
