"""
SmartCast Full Demo Launch — everything in one command.

Launches:
  1. Gazebo simulation (factory world + robots)
  2. FMS nodes (task_manager, task_allocator, execution_monitor)
  3. AMR executors (3x)
  4. Cobot executors (2x)
  5. Scenario runner (auto-starts demo after Gazebo loads)

Usage:
  ros2 launch smartcast_bringup full_demo.launch.py
"""
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription, TimerAction, DeclareLaunchArgument,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    gz_share = get_package_share_directory('smartcast_gazebo')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # ---- 1. Gazebo Simulation ----
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_share, 'launch', 'factory_sim.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items(),
    )

    # ---- 2. FMS Nodes ----
    task_manager = Node(
        package='smartcast_fms',
        executable='task_manager',
        name='task_manager',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    task_allocator = Node(
        package='smartcast_fms',
        executable='task_allocator',
        name='task_allocator',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    execution_monitor = Node(
        package='smartcast_fms',
        executable='execution_monitor',
        name='execution_monitor',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    # ---- 3. AMR Executors ----
    amr_executors = []
    for i in range(1, 4):
        amr_executors.append(Node(
            package='smartcast_fms',
            executable='amr_executor',
            name=f'amr{i}_executor',
            parameters=[{
                'amr_name': f'amr{i}',
                'use_sim_time': use_sim_time,
            }],
            output='screen',
        ))

    # ---- 4. Cobot Executors ----
    cobot_mfg = Node(
        package='smartcast_fms',
        executable='cobot_executor',
        name='cobot_mfg_executor',
        parameters=[{
            'cobot_name': 'mfg',
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    cobot_stk = Node(
        package='smartcast_fms',
        executable='cobot_executor',
        name='cobot_stk_executor',
        parameters=[{
            'cobot_name': 'stk',
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    # ---- 5. Scenario Runner (auto-starts demo) ----
    scenario_runner = Node(
        package='smartcast_fms',
        executable='scenario_runner',
        name='scenario_runner',
        parameters=[{
            'auto_start': True,
            'start_delay': 15.0,  # wait for Gazebo to fully load
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),

        # Start Gazebo simulation (factory + robots)
        gazebo_launch,

        # FMS nodes (after 22s — all models spawned by then)
        TimerAction(period=22.0, actions=[task_manager]),
        TimerAction(period=23.0, actions=[task_allocator]),
        TimerAction(period=24.0, actions=[execution_monitor]),

        # AMR executors (after 25s)
        TimerAction(period=25.0, actions=amr_executors),

        # Cobot executors (after 25s)
        TimerAction(period=25.0, actions=[cobot_mfg, cobot_stk]),

        # Scenario runner (auto-starts demo after its own 15s internal delay)
        TimerAction(period=26.0, actions=[scenario_runner]),
    ])
