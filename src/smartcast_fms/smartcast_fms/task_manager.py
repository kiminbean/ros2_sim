"""
Task Manager — decomposes production orders into transport/manipulation tasks.

Mirrors casting-factory backend's 8-stage production flow:
  melting → molding → pouring → cooling → demolding → inspection → classification → storage

Publishes tasks to /fms/task_queue for the Task Allocator to pick up.
"""
import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


# Production stages in order
STAGES = [
    'melting', 'molding', 'pouring', 'cooling',
    'demolding', 'inspection', 'classification', 'storage',
]

# Transport tasks generated between stages (AMR routes)
TRANSPORT_BETWEEN = {
    ('pouring', 'cooling'): {
        'route': 'casting_to_demolding',
        'from_wp': 'pouring_pickup',
        'to_wp': 'cooling_pickup',
    },
    ('cooling', 'demolding'): {
        'route': 'casting_to_demolding',
        'from_wp': 'cooling_pickup',
        'to_wp': 'demolding_pickup',
    },
    ('demolding', 'inspection'): {
        'route': 'demolding_to_inspection',
        'from_wp': 'demolding_pickup',
        'to_wp': 'inspection_pickup',
    },
    ('classification', 'storage'): {
        'route': 'inspection_to_storage',
        'from_wp': 'inspection_pickup',
        'to_wp': 'storage_dropoff',
    },
}

# Cobot tasks at specific stages
COBOT_TASKS = {
    'pouring': {'cobot': 'mfg', 'action': 'pour', 'description': 'Pouring molten metal'},
    'demolding': {'cobot': 'stk', 'action': 'demold', 'description': 'Removing casting from mold'},
}


class TaskManager(Node):
    def __init__(self):
        super().__init__('task_manager')

        self.task_pub = self.create_publisher(String, '/fms/task_queue', 10)
        self.status_sub = self.create_subscription(
            String, '/fms/task_status', self._on_task_status, 10)
        self.order_sub = self.create_subscription(
            String, '/fms/new_order', self._on_new_order, 10)

        self.task_counter = 0
        self.active_orders = {}  # order_id -> current_stage_idx

        self.get_logger().info('Task Manager ready — awaiting production orders')

    def _on_new_order(self, msg: String):
        """Receive a new production order and decompose into task chain."""
        try:
            order = json.loads(msg.data)
        except json.JSONDecodeError:
            order = {'order_id': msg.data, 'product': 'D450', 'quantity': 1}

        order_id = order.get('order_id', f'ORD-AUTO-{self.task_counter:03d}')
        self.active_orders[order_id] = 0
        self.get_logger().info(f'New order: {order_id} — starting production pipeline')
        self._advance_stage(order_id)

    def _advance_stage(self, order_id: str):
        """Push the next task for this order."""
        idx = self.active_orders.get(order_id, 0)
        if idx >= len(STAGES):
            self.get_logger().info(f'Order {order_id} COMPLETED all stages')
            del self.active_orders[order_id]
            return

        stage = STAGES[idx]
        prev_stage = STAGES[idx - 1] if idx > 0 else None

        # Check if transport is needed between previous and current stage
        if prev_stage and (prev_stage, stage) in TRANSPORT_BETWEEN:
            transport = TRANSPORT_BETWEEN[(prev_stage, stage)]
            self._publish_task({
                'task_id': self._next_task_id(),
                'order_id': order_id,
                'type': 'transport',
                'stage': f'{prev_stage}_to_{stage}',
                'from_waypoint': transport['from_wp'],
                'to_waypoint': transport['to_wp'],
                'route': transport['route'],
                'priority': 'high' if stage in ('demolding', 'inspection') else 'medium',
            })

        # Check if cobot action is needed at this stage
        if stage in COBOT_TASKS:
            cobot = COBOT_TASKS[stage]
            self._publish_task({
                'task_id': self._next_task_id(),
                'order_id': order_id,
                'type': 'cobot',
                'stage': stage,
                'cobot': cobot['cobot'],
                'action': cobot['action'],
                'description': cobot['description'],
                'priority': 'high',
            })

        # Publish stage progression task
        self._publish_task({
            'task_id': self._next_task_id(),
            'order_id': order_id,
            'type': 'stage',
            'stage': stage,
            'stage_index': idx,
            'description': f'Execute {stage} stage',
        })

        self.active_orders[order_id] = idx + 1

    def _on_task_status(self, msg: String):
        """Handle task completion/failure and advance pipeline."""
        try:
            status = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        order_id = status.get('order_id')
        task_status = status.get('status', '')

        if task_status == 'completed' and order_id in self.active_orders:
            self.get_logger().info(
                f"Task {status.get('task_id')} completed for {order_id}")
            self._advance_stage(order_id)
        elif task_status == 'failed':
            self.get_logger().warn(
                f"Task {status.get('task_id')} FAILED for {order_id}: "
                f"{status.get('reason', 'unknown')}")

    def _publish_task(self, task: dict):
        msg = String()
        msg.data = json.dumps(task)
        self.task_pub.publish(msg)
        self.get_logger().info(
            f"Published task: {task['task_id']} [{task['type']}] "
            f"stage={task.get('stage', 'N/A')}")

    def _next_task_id(self) -> str:
        self.task_counter += 1
        return f'TSK-{self.task_counter:04d}'


def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
