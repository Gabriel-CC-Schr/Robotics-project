"""Localization (AMCL on the generated map) + Nav2 + mission_manager.
Run after sim.launch.py is up:

ros2 launch warehouse_bringup nav.launch.py
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _mission_node(context):
    setup_path = LaunchConfiguration('setup_path').perform(context)
    with open(os.path.join(setup_path, 'robot.yaml')) as f:
        ns = yaml.safe_load(f)['system']['ros2']['namespace']
    stations = os.path.join(get_package_share_directory('warehouse_mission'),
                            'config', 'stations.yaml')
    return [Node(package='warehouse_mission', executable='mission_manager',
                 namespace=ns, parameters=[stations, {'use_sim_time': True}],
                 output='screen',
                 condition=IfCondition(LaunchConfiguration('mission')))]


def generate_launch_description():
    demos = get_package_share_directory('clearpath_nav2_demos')
    nav_pkg = get_package_share_directory('warehouse_navigation')

    args = [
        DeclareLaunchArgument('setup_path',
                              default_value=os.path.expanduser('~/clearpath/')),
        DeclareLaunchArgument('map',
                              default_value=os.path.join(nav_pkg, 'maps', 'warehouse.yaml')),
        DeclareLaunchArgument('mission', default_value='true'),
    ]
    common = {'setup_path': LaunchConfiguration('setup_path'),
              'use_sim_time': 'true'}

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(demos, 'launch', 'localization.launch.py')),
        launch_arguments={**common, 'map': LaunchConfiguration('map')}.items())
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(demos, 'launch', 'nav2.launch.py')),
        launch_arguments=common.items())

    return LaunchDescription(args + [
        localization,
        TimerAction(period=5.0, actions=[nav2]),
        TimerAction(period=10.0, actions=[OpaqueFunction(function=_mission_node)]),
    ])
