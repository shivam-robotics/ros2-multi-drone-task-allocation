from glob import glob
import os
from setuptools import setup, find_packages

package_name = 'swarm_research'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
        data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('swarm_research/launch/*.launch.py')),
    ],


    install_requires=['setuptools', 'rclpy'],
    zip_safe=True,
    maintainer='Shivam',
    maintainer_email='shivam@robotics.com',
    description='Swarm robotics research',
    license='All rights reserved',
    entry_points={
        'console_scripts': [
            'task_manager=swarm_research.nodes.task_manager:main',
            'drone_controller1=swarm_research.nodes.drone_controller1:main',
            'drone_controller2=swarm_research.nodes.drone_controller2:main',
            'drone1_physics = swarm_research.nodes.drone1_physics:main',
            'drone2_physics = swarm_research.nodes.drone2_physics:main',
            'comm_simulator=swarm_research.nodes.comm_simulator:main',
            'data_logger=swarm_research.nodes.data_logger:main',
        ],
    },
)