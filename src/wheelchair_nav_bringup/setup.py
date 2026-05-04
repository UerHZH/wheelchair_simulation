from setuptools import find_packages, setup
from glob import glob

package_name = 'wheelchair_nav_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='Nav2 bringup package for wheelchair navigation simulation',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gps_initialpose_bridge = wheelchair_nav_bringup.gps_initialpose_bridge:main',
            'gps_map_odom_bridge = wheelchair_nav_bringup.gps_map_odom_bridge:main',
        ],
    },
)
