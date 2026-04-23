from setuptools import find_packages, setup

package_name = 'wheelchair_lqr_control'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/lqr_control.launch.py']),
        ('share/' + package_name + '/config', ['config/lqr_params.yaml']),
    ],
    install_requires=['setuptools', 'numpy', 'scipy'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'lqr_controller = wheelchair_lqr_control.lqr_controller:main',
            'rl_lqr_cem_tuner = wheelchair_lqr_control.rl_lqr_cem_tuner:main',
        ],
    },
)
