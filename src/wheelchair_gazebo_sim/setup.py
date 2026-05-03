from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'wheelchair_gazebo_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',  glob('launch/*.py')),
        ('share/' + package_name + '/models/wheelchair', glob('models/wheelchair/*')),
        ('share/' + package_name + '/models/wheelchair_nav', glob('models/wheelchair_nav/*')),
        ('share/' + package_name + '/urdf',    glob('urdf/*.xacro')),
        ('share/' + package_name + '/config',  glob('config/*.yaml')),
        ('share/' + package_name + '/worlds',  glob('worlds/*')),
        ('share/' + package_name + '/rviz',    glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='二轮自平衡轮椅 Gazebo 仿真包',
    license='MIT',
    entry_points={
        'console_scripts': [
            'torque_bridge = wheelchair_gazebo_sim.torque_bridge:main',
            'velocity_bridge = wheelchair_gazebo_sim.velocity_bridge:main',
            'cmd_vel_bridge = wheelchair_gazebo_sim.cmd_vel_bridge:main',
            'target_sender = wheelchair_gazebo_sim.target_sender:main',
            'publish_joint_states = wheelchair_gazebo_sim.publish_joint_states:main',
            'episode_reset_manager = wheelchair_gazebo_sim.episode_reset_manager:main',
        ],
    },
)
