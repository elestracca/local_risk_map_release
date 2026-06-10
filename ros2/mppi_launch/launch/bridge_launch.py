#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

def generate_launch_description():
    mppi_params_file = os.path.join(
        os.path.expanduser('~/ros2_humble/src/ros2/mppi_launch/config'),
        'mppi_params.yaml'
    )

    configured_params = RewrittenYaml(
        source_file=mppi_params_file,
        param_rewrites={},
        root_key='',
        convert_types=True
    )

    # Nodo controller_server solo con MPPI
    controller_server_node = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[configured_params],
        arguments=['--ros-args', '--log-level', 'info'],
    )

    ld = LaunchDescription()
    ld.add_action(controller_server_node)
    return ld

if __name__ == '__main__':
    generate_launch_description()
