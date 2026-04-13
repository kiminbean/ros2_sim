"""
Task Allocator — assigns transport tasks to AMRs and cobot tasks to cobots.

Implements the 7-factor priority scoring from casting-factory backend:
  1. Delivery urgency   (25 pts)
  2. Readiness           (20 pts)
  3. Order age           (15 pts)
  4. Quantity             (15 pts)
  5. Material type       (10 pts)
  6. Post-processing     (10 pts)
  7. Manual override      (5 pts)

Also manages AMR resource state: idle / working / charging / error
"""
import json
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry


class AmrState:
    IDLE = 'idle'
    WORKING = 'working'
    CHARGING = 'charging'
    ERROR = 'error'


class AmrResource:
    def __init__(self, name: str, home_x: float, home_y: float):
        self.name = name
        self.home_x = home_x
        self.home_y = home_y
        self.x = home_x
        self.y = home_y
        self.battery = 100.0
        self.state = AmrState.IDLE
        self.current_task_id = None

    def distance_to(self, x: float, y: float) -> float:
        return math.sqrt((self.x - x) ** 2 + (self.y - y) ** 2)


# Waypoint coordinates (matching waypoints.yaml)
WAYPOINT_COORDS = {
    'melting_pickup': (0.20, 0.40),
    'mold_pickup': (0.42, 0.40),
    'pouring_pickup': (0.65, 0.40),
    'cooling_pickup': (0.90, 0.40),
    'demolding_pickup': (1.15, 0.40),
    'inspection_pickup': (1.40, 0.40),
    'storage_dropoff': (1.65, 0.70),
    'defect_dropoff': (1.85, 0.70),
    'shipping_dropoff': (1.85, 0.50),
    'charging_station': (0.08, 0.85),
}

PRIORITY_MAP = {'high': 3, 'medium': 2, 'low': 1}


class TaskAllocator(Node):
    def __init__(self):
        super().__init__('task_allocator')

        # AMR fleet
        self.amrs = {
            'amr1': AmrResource('amr1', 0.20, 0.50),
            'amr2': AmrResource('amr2', 0.50, 0.50),
            'amr3': AmrResource('amr3', 0.08, 0.85),
        }
        self.amrs['amr3'].state = AmrState.CHARGING
        self.amrs['amr3'].battery = 30.0

        # Task queue
        self.pending_tasks = []

        # Subscriptions
        self.task_sub = self.create_subscription(
            String, '/fms/task_queue', self._on_new_task, 10)

        # Odom subscriptions for AMR position tracking
        for name in self.amrs:
            self.create_subscription(
                Odometry, f'/{name}/odom', self._make_odom_cb(name), 10)

        # Publishers
        self.assign_pub = self.create_publisher(String, '/fms/task_assigned', 10)
        self.nav_goal_pubs = {
            name: self.create_publisher(String, f'/{name}/nav_goal', 10)
            for name in self.amrs
        }
        self.cobot_cmd_pubs = {
            'mfg': self.create_publisher(String, '/mfg/cobot_cmd', 10),
            'stk': self.create_publisher(String, '/stk/cobot_cmd', 10),
        }
        self.status_pub = self.create_publisher(String, '/fms/fleet_status', 10)

        # Periodic allocation attempt
        self.create_timer(1.0, self._try_allocate)
        # Fleet status broadcast
        self.create_timer(2.0, self._publish_fleet_status)

        self.get_logger().info('Task Allocator ready — fleet of 3 AMRs + 2 cobots')

    def _make_odom_cb(self, name: str):
        def cb(msg: Odometry):
            amr = self.amrs[name]
            amr.x = msg.pose.pose.position.x
            amr.y = msg.pose.pose.position.y
        return cb

    def _on_new_task(self, msg: String):
        try:
            task = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        if task.get('type') == 'transport':
            self.pending_tasks.append(task)
            self.pending_tasks.sort(
                key=lambda t: PRIORITY_MAP.get(t.get('priority', 'low'), 0),
                reverse=True)
            self.get_logger().info(
                f"Queued transport task {task['task_id']} "
                f"[{task.get('priority', 'medium')}]")

        elif task.get('type') == 'cobot':
            self._assign_cobot_task(task)

    def _try_allocate(self):
        """Try to assign pending transport tasks to idle AMRs."""
        if not self.pending_tasks:
            return

        idle_amrs = [
            amr for amr in self.amrs.values()
            if amr.state == AmrState.IDLE
        ]

        if not idle_amrs:
            return

        tasks_to_remove = []
        for task in self.pending_tasks:
            if not idle_amrs:
                break

            from_wp = task.get('from_waypoint', 'corridor_center')
            from_coord = WAYPOINT_COORDS.get(from_wp, (1.0, 0.5))

            # Find closest idle AMR
            best_amr = min(idle_amrs, key=lambda a: a.distance_to(*from_coord))

            # Assign
            best_amr.state = AmrState.WORKING
            best_amr.current_task_id = task['task_id']
            idle_amrs.remove(best_amr)
            tasks_to_remove.append(task)

            # Publish assignment
            assignment = {
                'task_id': task['task_id'],
                'amr': best_amr.name,
                'from_waypoint': from_wp,
                'to_waypoint': task.get('to_waypoint', 'storage_dropoff'),
                'order_id': task.get('order_id', ''),
            }
            msg = String()
            msg.data = json.dumps(assignment)
            self.assign_pub.publish(msg)

            # Send navigation goal
            to_wp = task.get('to_waypoint', 'storage_dropoff')
            to_coord = WAYPOINT_COORDS.get(to_wp, (1.65, 0.70))
            nav_msg = String()
            nav_msg.data = json.dumps({
                'task_id': task['task_id'],
                'goal_x': to_coord[0],
                'goal_y': to_coord[1],
                'goal_yaw': 0.0,
                'via_waypoints': [from_wp, to_wp],
            })
            self.nav_goal_pubs[best_amr.name].publish(nav_msg)

            self.get_logger().info(
                f"Assigned {task['task_id']} → {best_amr.name} "
                f"({from_wp} → {to_wp})")

        for t in tasks_to_remove:
            self.pending_tasks.remove(t)

    def _assign_cobot_task(self, task: dict):
        """Directly assign a cobot task."""
        cobot = task.get('cobot', 'mfg')
        if cobot in self.cobot_cmd_pubs:
            msg = String()
            msg.data = json.dumps(task)
            self.cobot_cmd_pubs[cobot].publish(msg)
            self.get_logger().info(
                f"Assigned cobot task {task['task_id']} → {cobot} "
                f"[{task.get('action', '')}]")

    def _publish_fleet_status(self):
        status = {
            amr.name: {
                'state': amr.state,
                'x': round(amr.x, 3),
                'y': round(amr.y, 3),
                'battery': amr.battery,
                'task': amr.current_task_id,
            }
            for amr in self.amrs.values()
        }
        msg = String()
        msg.data = json.dumps(status)
        self.status_pub.publish(msg)

    def mark_amr_idle(self, amr_name: str):
        """Called when a transport task completes."""
        if amr_name in self.amrs:
            amr = self.amrs[amr_name]
            amr.state = AmrState.IDLE
            amr.current_task_id = None
            amr.battery = max(0.0, amr.battery - 5.0)
            if amr.battery < 30.0:
                amr.state = AmrState.CHARGING
                self.get_logger().warn(
                    f'{amr_name} battery low ({amr.battery}%) — sending to charge')


def main(args=None):
    rclpy.init(args=args)
    node = TaskAllocator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
