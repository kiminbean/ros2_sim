"""
Cobot Executor — controls MyCobot280 joint positions for pick-and-place tasks.

Actions:
  - pour: Move to pouring position, tilt, return to home
  - demold: Move to demolding position, grip, lift, place, return
  - home: Return all joints to zero position

Publishes joint commands to Gazebo joint position controller.
"""
import json
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float64MultiArray


# Predefined joint configurations (6 joints, radians)
JOINT_CONFIGS = {
    'home': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    'ready': [0.0, -0.5, 0.8, 0.0, -0.3, 0.0],

    # Pouring sequence
    'pour_approach': [0.0, -0.8, 1.2, 0.0, -0.4, 0.0],
    'pour_tilt': [0.0, -0.8, 1.2, 0.0, -0.4, 1.2],  # rotate wrist to pour
    'pour_return': [0.0, -0.5, 0.8, 0.0, -0.3, 0.0],

    # Demolding sequence
    'demold_approach': [0.0, -0.6, 1.0, 0.0, -0.4, 0.0],
    'demold_grip': [0.0, -0.8, 1.4, 0.0, -0.6, 0.0],
    'demold_lift': [0.0, -0.3, 0.6, 0.0, -0.3, 0.0],
    'demold_place': [1.57, -0.3, 0.6, 0.0, -0.3, 0.0],  # rotate base 90°
    'demold_release': [1.57, -0.6, 1.0, 0.0, -0.4, 0.0],

    # Stacking sequence
    'stack_pick': [0.0, -0.7, 1.2, 0.0, -0.5, 0.0],
    'stack_lift': [0.0, -0.3, 0.5, 0.0, -0.2, 0.0],
    'stack_place': [-1.57, -0.5, 0.8, 0.0, -0.3, 0.0],
}

# Action sequences
ACTION_SEQUENCES = {
    'pour': ['ready', 'pour_approach', 'pour_tilt', 'pour_approach', 'pour_return', 'home'],
    'demold': ['ready', 'demold_approach', 'demold_grip', 'demold_lift',
               'demold_place', 'demold_release', 'home'],
    'stack': ['ready', 'stack_pick', 'stack_lift', 'stack_place', 'home'],
    'home': ['home'],
}


class CobotExecutor(Node):
    def __init__(self):
        super().__init__('cobot_executor')

        self.declare_parameter('cobot_name', 'mfg')
        self.cobot_name = self.get_parameter('cobot_name').value

        self.prefix = f'{self.cobot_name}_'

        # Publisher for Gazebo joint position commands
        self.joint_cmd_pub = self.create_publisher(
            Float64MultiArray, f'/{self.prefix}joint_cmd', 10)

        # Command subscription
        self.create_subscription(
            String, f'/{self.cobot_name}/cobot_cmd', self._on_command, 10)

        # Status publisher
        self.status_pub = self.create_publisher(String, '/fms/task_status', 10)

        # Execution state
        self.executing = False
        self.current_sequence = []
        self.sequence_index = 0
        self.current_task_id = None
        self.current_order_id = None

        # Timer for stepping through sequences
        self.step_timer = self.create_timer(2.0, self._step_sequence)

        self.get_logger().info(
            f'Cobot Executor [{self.cobot_name}] initialized')

    def _on_command(self, msg: String):
        try:
            cmd = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        action = cmd.get('action', 'home')
        self.current_task_id = cmd.get('task_id', 'unknown')
        self.current_order_id = cmd.get('order_id', '')

        if action not in ACTION_SEQUENCES:
            self.get_logger().warn(f'Unknown action: {action}')
            return

        if self.executing:
            self.get_logger().warn(
                f'{self.cobot_name} busy — queuing {action}')
            return

        self.get_logger().info(
            f'{self.cobot_name}: Starting action [{action}] '
            f'task={self.current_task_id}')

        self.current_sequence = ACTION_SEQUENCES[action]
        self.sequence_index = 0
        self.executing = True

    def _step_sequence(self):
        """Move to next joint configuration in the sequence."""
        if not self.executing:
            return

        if self.sequence_index >= len(self.current_sequence):
            # Sequence complete
            self.executing = False
            self.get_logger().info(
                f'{self.cobot_name}: Action completed — task={self.current_task_id}')
            self._report_completed()
            return

        config_name = self.current_sequence[self.sequence_index]
        joints = JOINT_CONFIGS.get(config_name, JOINT_CONFIGS['home'])

        msg = Float64MultiArray()
        msg.data = joints
        self.joint_cmd_pub.publish(msg)

        self.get_logger().info(
            f'{self.cobot_name}: Step {self.sequence_index + 1}/'
            f'{len(self.current_sequence)} → {config_name}')

        self.sequence_index += 1

    def _report_completed(self):
        msg = String()
        msg.data = json.dumps({
            'task_id': self.current_task_id,
            'cobot': self.cobot_name,
            'order_id': self.current_order_id,
            'status': 'completed',
        })
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CobotExecutor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
