"""
Spawner node — spawns factory models into Gazebo via /gzserver/spawn_entity.

Uses simulation_interfaces/srv/SpawnEntity (ROS standard).
Reads URDF files from /tmp and spawns them sequentially.
"""
import os
import math
import rclpy
from rclpy.node import Node
from simulation_interfaces.srv import SpawnEntity
from geometry_msgs.msg import PoseStamped


class Spawner(Node):
    def __init__(self):
        super().__init__('spawner')

        self.client = self.create_client(SpawnEntity, '/gzserver/spawn_entity')
        self.get_logger().info('Waiting for /gzserver/spawn_entity service...')
        self.client.wait_for_service()
        self.get_logger().info('Service available!')

        # Models to spawn: (name, urdf_tmp_file, x, y, z, yaw)
        self.models = []
        self.current_idx = 0

        # Read model list from parameters
        self.declare_parameter('model_files', [''])
        self.declare_parameter('model_names', [''])
        self.declare_parameter('model_x', [0.0])
        self.declare_parameter('model_y', [0.0])
        self.declare_parameter('model_z', [0.0])

        files = self.get_parameter('model_files').value
        names = self.get_parameter('model_names').value
        xs = self.get_parameter('model_x').value
        ys = self.get_parameter('model_y').value
        zs = self.get_parameter('model_z').value

        for i in range(len(names)):
            if i < len(files) and files[i]:
                self.models.append({
                    'name': names[i] if i < len(names) else f'model_{i}',
                    'file': files[i],
                    'x': xs[i] if i < len(xs) else 0.0,
                    'y': ys[i] if i < len(ys) else 0.0,
                    'z': zs[i] if i < len(zs) else 0.0,
                })

        if self.models:
            self.get_logger().info(f'Spawning {len(self.models)} models...')
            self.spawn_timer = self.create_timer(2.0, self._spawn_next)
        else:
            self.get_logger().warn('No models to spawn!')

    def _spawn_next(self):
        if self.current_idx >= len(self.models):
            self.spawn_timer.cancel()
            self.get_logger().info('All models spawned!')
            # Shut down after spawning
            raise SystemExit(0)

        model = self.models[self.current_idx]
        self.current_idx += 1

        # Read URDF from file
        try:
            with open(model['file'], 'r') as f:
                urdf_string = f.read()
        except FileNotFoundError:
            self.get_logger().error(f"File not found: {model['file']}")
            return

        req = SpawnEntity.Request()
        req.name = model['name']
        req.allow_renaming = True
        req.resource_string = urdf_string
        req.initial_pose = PoseStamped()
        req.initial_pose.pose.position.x = model['x']
        req.initial_pose.pose.position.y = model['y']
        req.initial_pose.pose.position.z = model['z']

        self.get_logger().info(
            f"Spawning '{model['name']}' at ({model['x']:.2f}, {model['y']:.2f}, {model['z']:.2f})...")

        future = self.client.call_async(req)
        future.add_done_callback(self._spawn_done)

    def _spawn_done(self, future):
        try:
            result = future.result()
            if result.result.result == 1:  # RESULT_OK
                self.get_logger().info(
                    f"  -> Spawned as '{result.entity_name}'")
            else:
                self.get_logger().error(
                    f"  -> Failed: {result.result.error_message}")
        except Exception as e:
            self.get_logger().error(f"  -> Service call failed: {e}")


def main(args=None):
    rclpy.init(args=args)
    try:
        node = Spawner()
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
