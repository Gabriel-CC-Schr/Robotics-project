"""Localization (AMCL on a saved map, config/localization.yaml) + our A* pathfinder (+ mission_manager).
Start the simulation first (robot.launch.py does both for you).

ros2 launch warehouse_pathfinding pathfinding.launch.py \
    world:=ours map:=/path/to/map.yaml x:=0.0 y:=-7.65 yaw:=1.5708

world: ours | clearpath   (picks the blackout-zone list; obstacle world = ours)
x/y/yaw: where the robot starts ON THE MAP, used as AMCL's initial pose.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from nav2_common.launch import RewrittenYaml


def _nodes(context):
    cfg = lambda name: LaunchConfiguration(name).perform(context)
    setup_path = cfg('setup_path')
    with open(os.path.join(setup_path, 'robot.yaml')) as f:
        ns = yaml.safe_load(f)['system']['ros2']['namespace']
    share = get_package_share_directory('warehouse_pathfinding')
    world = cfg('world')
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    # Same as clearpath_nav2_demos/launch/localization.launch.py, but with our
    # AMCL parameters (see config/localization.yaml).
    amcl_params = RewrittenYaml(
        source_file=os.path.join(share, 'config', 'localization.yaml'),
        param_rewrites={'scan_topic': f'/{ns}/sensors/lidar2d_0/scan'},
        convert_types=True)
    localization = GroupAction([
        PushRosNamespace(ns),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('nav2_bringup'), 'launch', 'localization_launch.py')),
            launch_arguments={'namespace': ns, 'map': cfg('map'), 'use_sim_time': 'true',
                              'params_file': amcl_params}.items()),
    ])

    pathfinder = Node(
        package='warehouse_pathfinding', executable='pathfinder', namespace=ns,
        output='screen', remappings=tf_remaps,
        parameters=[os.path.join(share, 'config', 'pathfinder.yaml'), {
            'use_sim_time': True,
            'world': world,
            'zones_file': cfg('zones'),
            'publish_initial_pose': True,
            'initial_pose': [float(cfg('x')), float(cfg('y')), float(cfg('yaw'))],
            'block_wait': float(cfg('block_wait')),
        }])

    actions = [localization, TimerAction(period=3.0, actions=[pathfinder])]

    # Each world has its own pickup/delivery stations.
    stations_file = {'clearpath': 'stations_clearpath.yaml', 'ours': 'stations.yaml'}[world]
    if cfg('mission') == 'true':
        stations = os.path.join(get_package_share_directory('warehouse_mission'),
                                'config', stations_file)
        actions.append(TimerAction(period=5.0, actions=[Node(
            package='warehouse_mission', executable='mission_manager', namespace=ns,
            output='screen',
            parameters=[stations, {'use_sim_time': True,
                                   'publish_initial_pose': False}])]))  # pathfinder does it
    return actions


def generate_launch_description():
    share = get_package_share_directory('warehouse_pathfinding')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='clearpath', choices=['clearpath', 'ours']),
        DeclareLaunchArgument('map', description='map YAML for AMCL and the planner'),
        DeclareLaunchArgument('zones', default_value=os.path.join(share, 'config', 'blackout_zones.yaml')),
        DeclareLaunchArgument('setup_path', default_value='/root/clearpath/'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('mission', default_value='true', choices=['true', 'false']),
        # Seconds to wait for an unexpected obstacle to move before replanning.
        DeclareLaunchArgument('block_wait', default_value='2.0'),
        OpaqueFunction(function=_nodes),
    ])
