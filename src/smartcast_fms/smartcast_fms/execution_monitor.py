"""
Execution Monitor — tracks all active tasks, detects timeouts, logs state transitions.

Provides a centralized view of the entire factory operation:
  - AMR positions & states
  - Cobot action status
  - Production stage progress
  - Task completion rates
"""
import json
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class TaskRecord:
    def __init__(self, task_id: str, task_type: str, order_id: str):
        self.task_id = task_id
        self.task_type = task_type
        self.order_id = order_id
        self.status = 'assigned'
        self.assigned_to = ''
        self.start_time = time.time()
        self.end_time = None
        self.timeout_sec = 60.0 if task_type == 'transport' else 30.0


class ExecutionMonitor(Node):
    def __init__(self):
        super().__init__('execution_monitor')

        self.active_tasks = {}  # task_id -> TaskRecord
        self.completed_count = 0
        self.failed_count = 0
        self.total_orders_completed = 0

        # Subscriptions
        self.create_subscription(
            String, '/fms/task_assigned', self._on_assigned, 10)
        self.create_subscription(
            String, '/fms/task_status', self._on_status, 10)
        self.create_subscription(
            String, '/fms/fleet_status', self._on_fleet_status, 10)
        self.create_subscription(
            String, '/fms/task_queue', self._on_queued, 10)

        # Publisher for dashboard
        self.dashboard_pub = self.create_publisher(
            String, '/fms/dashboard', 10)

        # Timeout checker
        self.create_timer(5.0, self._check_timeouts)
        # Dashboard update
        self.create_timer(3.0, self._publish_dashboard)

        self.fleet_status = {}

        self.get_logger().info('Execution Monitor running')

    def _on_queued(self, msg: String):
        try:
            task = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        task_id = task.get('task_id', '')
        if task_id and task_id not in self.active_tasks:
            record = TaskRecord(
                task_id, task.get('type', 'unknown'), task.get('order_id', ''))
            record.status = 'queued'
            self.active_tasks[task_id] = record

    def _on_assigned(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        task_id = data.get('task_id', '')
        if task_id in self.active_tasks:
            self.active_tasks[task_id].status = 'in_progress'
            self.active_tasks[task_id].assigned_to = data.get('amr', '')
            self.active_tasks[task_id].start_time = time.time()
        self.get_logger().info(
            f"MONITOR: {task_id} assigned to {data.get('amr', 'unknown')}")

    def _on_status(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        task_id = data.get('task_id', '')
        status = data.get('status', '')

        if task_id in self.active_tasks:
            self.active_tasks[task_id].status = status
            self.active_tasks[task_id].end_time = time.time()

            if status == 'completed':
                self.completed_count += 1
                duration = self.active_tasks[task_id].end_time - self.active_tasks[task_id].start_time
                self.get_logger().info(
                    f'MONITOR: {task_id} completed in {duration:.1f}s')
                del self.active_tasks[task_id]
            elif status == 'failed':
                self.failed_count += 1
                self.get_logger().warn(
                    f"MONITOR: {task_id} FAILED — {data.get('reason', '')}")
                del self.active_tasks[task_id]

    def _on_fleet_status(self, msg: String):
        try:
            self.fleet_status = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _check_timeouts(self):
        now = time.time()
        for task_id, record in list(self.active_tasks.items()):
            if record.status == 'in_progress':
                elapsed = now - record.start_time
                if elapsed > record.timeout_sec:
                    self.get_logger().error(
                        f'TIMEOUT: {task_id} exceeded {record.timeout_sec}s '
                        f'(assigned to {record.assigned_to})')
                    record.status = 'timeout'
                    self.failed_count += 1

    def _publish_dashboard(self):
        active_list = [
            {
                'task_id': r.task_id,
                'type': r.task_type,
                'status': r.status,
                'assigned_to': r.assigned_to,
                'elapsed_sec': round(time.time() - r.start_time, 1),
            }
            for r in self.active_tasks.values()
        ]

        dashboard = {
            'active_tasks': active_list,
            'completed': self.completed_count,
            'failed': self.failed_count,
            'fleet': self.fleet_status,
        }

        msg = String()
        msg.data = json.dumps(dashboard)
        self.dashboard_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ExecutionMonitor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
