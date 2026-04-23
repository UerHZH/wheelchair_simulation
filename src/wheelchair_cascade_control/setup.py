from setuptools import find_packages, setup

package_name = 'wheelchair_cascade_control'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/cascade_control.launch.py']),
        ('share/' + package_name + '/config', ['config/cascade_params.yaml']),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'cascade_controller = wheelchair_cascade_control.cascade_controller:main',
            'rl_cascade_cem_tuner = wheelchair_cascade_control.rl_cascade_cem_tuner:main',
        ],
    },
)
