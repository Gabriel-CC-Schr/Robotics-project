"""Localization (AMCL on a saved map, config/localization.yaml) + our A* pathfinder (+ mission_manager).
Start the simulation first (robot.launch.py does both for you).

ros2 launch warehouse_pathfinding pathfinding.launch.py \
    world:=ours map:=/path/to/map.yaml x:=0.0 y:=-7.65 yaw:=1.5708

world: ours | clearpath   (picks the blackout-zone list; obstacle world = ours)
x/y/yaw: where the robot starts ON THE MAP, used as AMCL's initial pose.
"""
import math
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

    # The robot only has a 3D lidar (Velodyne VLP-16, sensors/lidar3d_0/points).
    # AMCL and the pathfinder take a LaserScan, so flatten every point between
    # min_height and max_height above the floor (base_link is at floor level)
    # into one 360 deg scan. This also catches obstacles above or below the old
    # 2D lidar's single plane, e.g. shelf edges and cart tops.
    flatten = Node(
        package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
        name='lidar3d_flattener', namespace=ns, output='screen',
        remappings=tf_remaps + [('cloud_in', 'sensors/lidar3d_0/points'),
                                ('scan', 'sensors/lidar3d_0/flat_scan')],
        parameters=[{
            'use_sim_time': True,
            'target_frame': 'base_link',
            'transform_tolerance': 0.05,
            'min_height': 0.10,          # m; drops floor returns
            'max_height': 2.00,          # m; anything the robot could hit
            'angle_min': -math.pi,
            'angle_max': math.pi,
            'angle_increment': math.radians(0.4),   # VLP-16 horizontal resolution in sim
            'scan_time': 0.05,           # 20 Hz
            'range_min': 0.9,            # VLP-16 sim minimum range
            'range_max': 30.0,
            'use_inf': True,
        }])

    # Same as clearpath_nav2_demos/launch/localization.launch.py, but with our
    # AMCL parameters (see config/localization.yaml).
    amcl_params = RewrittenYaml(
        source_file=os.path.join(share, 'config', 'localization.yaml'),
        param_rewrites={'scan_topic': f'/{ns}/sensors/lidar3d_0/flat_scan'},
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
            'speed_zones_file': cfg('speed_zones'),
            'speed_zones_enabled': cfg('speed_zones_enabled') == 'true',
            'publish_initial_pose': True,
            'initial_pose': [float(cfg('x')), float(cfg('y')), float(cfg('yaw'))],
            'block_wait': float(cfg('block_wait')),
        }])

    actions = [flatten, localization, TimerAction(period=3.0, actions=[pathfinder])]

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
        DeclareLaunchArgument('speed_zones', default_value=os.path.join(share, 'config', 'speed_zones.yaml')),
        DeclareLaunchArgument('speed_zones_enabled', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('setup_path', default_value='/root/clearpath/'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('mission', default_value='true', choices=['true', 'false']),
        # Seconds to wait for an unexpected obstacle to move before replanning.
        DeclareLaunchArgument('block_wait', default_value='2.0'),
        OpaqueFunction(function=_nodes),
    ])
