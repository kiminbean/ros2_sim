from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'smartcast_fms'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kiminbean',
    maintainer_email='kiminbean@todo.todo',
    description='Fleet Management System for SmartCast casting factory',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'task_manager = smartcast_fms.task_manager:main',
            'task_allocator = smartcast_fms.task_allocator:main',
            'amr_executor = smartcast_fms.amr_executor:main',
            'cobot_executor = smartcast_fms.cobot_executor:main',
            'execution_monitor = smartcast_fms.execution_monitor:main',
            'scenario_runner = smartcast_fms.scenario_runner:main',
            'spawner = smartcast_fms.spawner:main',
            'odom_to_tf = smartcast_fms.odom_to_tf:main',
        ],
    },
)
