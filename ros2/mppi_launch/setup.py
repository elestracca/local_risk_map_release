from setuptools import setup
from glob import glob
import os

package_name = 'mppi_launch'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    package_dir={'': 'src'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
    'console_scripts': [
        'test_goal_launch = mppi_launch.test_goal_launch:main',
        'plan_adapter_node = mppi_launch.plan_adapter_node:main',
        'speed_adapter_node = mppi_launch.speed_adapter_node:main',
    ],
    },  
)

