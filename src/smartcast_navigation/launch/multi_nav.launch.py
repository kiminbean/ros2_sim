"""
Multi-AMR navigation launch for SmartCast factory.
Launches Nav2 stack for each of the 3 PinkyPro AMRs with namespace isolation.
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import PushRosNamespace, SetRemap
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    nav_share = get_package_share_directory('smartcast_navigation')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    map_yaml = LaunchConfiguration('map', default=os.path.join(
        nav_share, 'maps', 'factory_map.yaml'))
    params_file = LaunchConfiguration('params_file', default=os.path.join(
        nav_share, 'params', 'nav2_params.yaml'))

    # AMR namespaces
    amr_names = ['amr1', 'amr2', 'amr3']

    nav2_launch_file = os.path.join(
        nav2_bringup_share, 'launch', 'bringup_launch.py')

    groups = []
    for name in amr_names:
        group = GroupAction([
            PushRosNamespace(name),

            # Remap scan and other topics to namespaced versions
            SetRemap('/scan', f'/{name}/scan'),
            SetRemap('/cmd_vel', f'/{name}/cmd_vel'),
            SetRemap('/odom', f'/{name}/odom'),
            SetRemap('/tf', f'/{name}/tf'),
            SetRemap('/tf_static', f'/{name}/tf_static'),

            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch_file),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'map': map_yaml,
                    'params_file': params_file,
                    'autostart': 'true',
                    'use_composition': 'false',
                }.items(),
            ),
        ])
        groups.append(group)

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map', default_value=os.path.join(
            nav_share, 'maps', 'factory_map.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(
            nav_share, 'params', 'nav2_params.yaml')),
        *groups,
    ])
