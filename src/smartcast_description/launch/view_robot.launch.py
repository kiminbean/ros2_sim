"""Launch RViz to view the PinkyPro AMR model."""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():
    desc_share = get_package_share_directory('smartcast_description')
    urdf_file = os.path.join(desc_share, 'urdf', 'pinkypro.urdf.xacro')
    robot_description = xacro.process_file(urdf_file, mappings={
        'prefix': '', 'use_sim': 'false',
    }).toxml()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(desc_share, 'rviz', 'view_robot.rviz')],
        ),
    ])
