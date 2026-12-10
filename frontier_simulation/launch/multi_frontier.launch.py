"""Launch the messaging master and frontier stack for each configured robot.

The config_file argument defaults to frontier_params.yaml. Its team section
sets the number of vehicles and the messaging master's communication settings.
"""

import math
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def create_frontier_actions(context):
    config_path = Path(LaunchConfiguration('config_file').perform(context))
    with config_path.open(encoding='utf-8') as config_file:
        config = yaml.safe_load(config_file)
    team = config['/**']['ros__parameters']['team']
    num_robots = team['num_robots']
    if type(num_robots) is not int or num_robots < 1:
        raise ValueError('team.num_robots must be a positive integer.')

    parameters = {'num_robots': num_robots}
    for name in ('communication_range', 'msg_reliability'):
        value = team[name]
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f'team.{name} must be a finite number.')
        parameters[name] = float(value)

    launch_path = (
        get_package_share_path('frontier_simulation')
        / 'launch/frontier_simulation.launch.py'
    )
    master = Node(
        package='frontier_simulation',
        executable='messaging_master',
        parameters=[parameters],
        output='screen',
    )
    vehicles = [
        GroupAction([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(launch_path)),
                launch_arguments={
                    'vehicle_name': f'uuv{index:02d}',
                    'config_file': str(config_path),
                }.items(),
            )
        ])
        for index in range(num_robots)
    ]
    return [master, *vehicles]


def generate_launch_description():
    config_path = (
        get_package_share_path('frontier_simulation')
        / 'config/frontier_params.yaml'
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=str(config_path),
            description='Frontier parameters, including team configuration.',
        ),
        OpaqueFunction(function=create_frontier_actions),
    ])