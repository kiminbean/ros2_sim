"""Launch all FMS nodes standalone (without Gazebo)."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='smartcast_fms', executable='task_manager',
             name='task_manager', output='screen'),
        Node(package='smartcast_fms', executable='task_allocator',
             name='task_allocator', output='screen'),
        Node(package='smartcast_fms', executable='execution_monitor',
             name='execution_monitor', output='screen'),
        Node(package='smartcast_fms', executable='amr_executor',
             name='amr1_executor',
             parameters=[{'amr_name': 'amr1'}], output='screen'),
        Node(package='smartcast_fms', executable='amr_executor',
             name='amr2_executor',
             parameters=[{'amr_name': 'amr2'}], output='screen'),
        Node(package='smartcast_fms', executable='amr_executor',
             name='amr3_executor',
             parameters=[{'amr_name': 'amr3'}], output='screen'),
        Node(package='smartcast_fms', executable='cobot_executor',
             name='cobot_mfg', parameters=[{'cobot_name': 'mfg'}], output='screen'),
        Node(package='smartcast_fms', executable='cobot_executor',
             name='cobot_stk', parameters=[{'cobot_name': 'stk'}], output='screen'),
        Node(package='smartcast_fms', executable='scenario_runner',
             name='scenario_runner',
             parameters=[{'auto_start': True, 'start_delay': 5.0}],
             output='screen'),
    ])
