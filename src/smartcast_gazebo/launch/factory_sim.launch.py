"""
SmartCast Factory — Gazebo simulation launch.

GZ_IP=127.0.0.1 enables gz transport discovery on localhost.
Uses GzServer for spawn_entity ROS service.
Bridge connects to gz transport (same localhost).
"""
import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, TimerAction, OpaqueFunction,
    SetEnvironmentVariable,
)
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from ros_gz_sim.actions import GzServer
import xacro


def launch_setup(context, *args, **kwargs):
    desc_share = get_package_share_directory('smartcast_description')
    gz_share = get_package_share_directory('smartcast_gazebo')
    world_file = os.path.join(gz_share, 'worlds', 'smartcast_factory.sdf')

    def process_xacro(file_name, mappings=None):
        path = os.path.join(desc_share, 'urdf', file_name)
        return xacro.process_file(path, mappings=mappings or {}).toxml()

    models = [
        ('factory', 'smartcast_factory.urdf.xacro', {}, 0, 0, 0),
        ('cobot_mfg', 'mycobot280.urdf.xacro',
         {'prefix': 'mfg_', 'parent': 'world', 'xyz': '0.65 0.20 0.0',
          'rpy': '0 0 0', 'define_parent_link': 'true'}, 0, 0, 0),
        ('cobot_stk', 'mycobot280.urdf.xacro',
         {'prefix': 'stk_', 'parent': 'world', 'xyz': '1.15 0.20 0.0',
          'rpy': '0 0 0', 'define_parent_link': 'true'}, 0, 0, 0),
        ('amr1', 'pinkypro.urdf.xacro', {'prefix': 'amr1/'}, 0.20, 0.50, 0.035),
        ('amr2', 'pinkypro.urdf.xacro', {'prefix': 'amr2/'}, 0.50, 0.50, 0.035),
        ('amr3', 'pinkypro.urdf.xacro', {'prefix': 'amr3/'}, 0.08, 0.85, 0.035),
    ]

    rsp_urdfs = {}
    tmp_files, names, xs, ys, zs = [], [], [], [], []

    for name, xacro_file, mappings, x, y, z in models:
        urdf = process_xacro(xacro_file, mappings)
        tmp_path = f'/tmp/smartcast_{name}.urdf'
        with open(tmp_path, 'w') as f:
            f.write(urdf)
        tmp_files.append(tmp_path)
        names.append(name)
        xs.append(float(x))
        ys.append(float(y))
        zs.append(float(z))

        if name.startswith('cobot_') or name.startswith('amr'):
            rsp_urdfs[name] = urdf

    # --- 1. GzServer (with GZ_IP=127.0.0.1 set globally) ---
    gz_server = GzServer(world_sdf_file=world_file)

    # --- 2. Spawner (uses /gzserver/spawn_entity ROS service) ---
    spawner = Node(
        package='smartcast_fms', executable='spawner',
        name='model_spawner',
        parameters=[{
            'model_files': tmp_files, 'model_names': names,
            'model_x': xs, 'model_y': ys, 'model_z': zs,
        }],
        output='screen',
    )

    # --- 3. RSPs ---
    rsps = []
    for ns, mname in [('mfg', 'cobot_mfg'), ('stk', 'cobot_stk')]:
        if mname in rsp_urdfs:
            rsps.append(Node(
                package='robot_state_publisher', executable='robot_state_publisher',
                namespace=ns,
                parameters=[{'robot_description': rsp_urdfs[mname], 'use_sim_time': True}],
            ))
    for mname in ['amr1', 'amr2', 'amr3']:
        if mname in rsp_urdfs:
            rsps.append(Node(
                package='robot_state_publisher', executable='robot_state_publisher',
                name=f'{mname}_rsp',
                parameters=[{'robot_description': rsp_urdfs[mname], 'use_sim_time': True}],
                remappings=[('robot_description', f'/{mname}/robot_description')],
            ))

    # --- 4. TF ---
    tf_nodes = []
    for amr in ['amr1', 'amr2', 'amr3']:
        tf_nodes.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'{amr}_world_to_odom',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--frame-id', 'world', '--child-frame-id', f'{amr}/odom'],
        ))
        tf_nodes.append(Node(
            package='smartcast_fms', executable='odom_to_tf',
            name=f'{amr}_odom_to_tf',
            parameters=[{'amr_name': amr}],
        ))

    # --- 5. Bridge ---
    bridge_args = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    for amr in ['amr1/', 'amr2/', 'amr3/']:
        bridge_args.extend([
            f'/{amr}cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            f'/{amr}odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/{amr}joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ])
    gz_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=bridge_args, output='screen',
    )

    return [
        gz_server,
        *rsps, *tf_nodes,
        TimerAction(period=5.0, actions=[spawner]),
        TimerAction(period=20.0, actions=[gz_bridge]),
    ]


def generate_launch_description():
    return LaunchDescription([
        # CRITICAL: Enable gz transport localhost discovery
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
