"""Spawn the Clearpath robot from config/robot.yaml in a warehouse world,
optionally with AMCL localization + our A* pathfinder (nav:=true).

ros2 launch robot.launch.py world:=clearpath nav:=true rviz:=true
ros2 launch robot.launch.py nav:=true beams:=true   # also show the lidar beams in RViz

world:
  clearpath           PROJECT WORLD (default): Clearpath's warehouse, our editable
                      copy in worlds/clearpath_warehouse.sdf. Localized on
                      maps/warehouse_map_clean.yaml (our SLAM map, trail speckles removed).
  clearpath_original  The same world straight from the clearpath_gz package, unedited.
                      Use it to check whether a problem comes from our edits.
  ours                our old warehouse        (src/other_worlds/worlds/warehouse.sdf)
  obstacle            our old warehouse + cart (src/other_worlds/worlds/warehouse_obstacle_demo.sdf)

clearpath_gz's simulation.launch.py only accepts its own world names, so our
worlds are passed to gz_sim.launch.py as absolute paths and the robot is
spawned separately. robot_spawn.launch.py needs the <world name> from the SDF,
which equals the file name for every world here.

With nav:=true the warehouse_interfaces, warehouse_mission and
warehouse_pathfinding packages must be built and sourced (run_robot.sh does it).
"""
import os
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

SIM_DIR = Path(__file__).resolve().parents[1]
OUR_WORLDS = SIM_DIR / 'src' / 'other_worlds' / 'worlds'
PROJECT_WORLDS = SIM_DIR / 'worlds'
CLEARPATH_MAP = SIM_DIR / 'maps' / 'warehouse_map_clean.yaml'

# world -> (gz world argument, SDF <world name>, zones key, map YAML, default spawn x y yaw)
WORLDS = {
    'ours': (str(OUR_WORLDS / 'warehouse'), 'warehouse', 'ours',
             SIM_DIR / 'src' / 'navigation' / 'maps' / 'warehouse.yaml', ('0.0', '-7.65', '1.5708')),
    'obstacle': (str(OUR_WORLDS / 'warehouse_obstacle_demo'), 'warehouse_obstacle_demo', 'ours',
                 SIM_DIR / 'src' / 'navigation' / 'maps' / 'warehouse.yaml', ('0.0', '-7.65', '1.5708')),
    # The project world. The SLAM run that made the map started at (0, 0),
    # so map and world frames line up.
    'clearpath': (str(PROJECT_WORLDS / 'clearpath_warehouse'), 'warehouse', 'clearpath',
                  CLEARPATH_MAP, ('0.0', '0.0', '0.0')),
    # Resolved through GZ_SIM_RESOURCE_PATH, which clearpath_gz points at its worlds.
    'clearpath_original': ('warehouse', 'warehouse', 'clearpath',
                           CLEARPATH_MAP, ('0.0', '0.0', '0.0')),
}


def _launch(context):
    cfg = lambda name: LaunchConfiguration(name).perform(context)
    gz_world, world_name, zones_key, map_yaml, spawn = WORLDS[cfg('world')]
    x, y, yaw = (cfg(n) or default for n, default in zip(('x', 'y', 'yaw'), spawn))
    setup_path = cfg('setup_path')
    clearpath_launch = Path(get_package_share_directory('clearpath_gz')) / 'launch'

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(clearpath_launch / 'gz_sim.launch.py')),
        # gz_sim.launch.py appends ".sdf" to this value.
        launch_arguments={'world': gz_world, 'setup_path': setup_path}.items())

    robot_spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(clearpath_launch / 'robot_spawn.launch.py')),
        launch_arguments={'world': world_name, 'setup_path': setup_path,
                          'use_sim_time': 'true', 'rviz': cfg('rviz'),
                          'x': x, 'y': y, 'z': cfg('z'), 'yaw': yaw}.items())

    actions = [gz_sim, robot_spawn]
    if cfg('nav') == 'true':
        pathfinding = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('warehouse_pathfinding'), 'launch', 'pathfinding.launch.py')),
            launch_arguments={'world': zones_key, 'map': str(map_yaml), 'setup_path': setup_path,
                              'x': x, 'y': y, 'yaw': yaw, 'mission': cfg('mission')}.items())
        nav = [pathfinding]
        if cfg('beams') == 'true':
            with open(os.path.join(setup_path, 'robot.yaml')) as f:
                ns = yaml.safe_load(f)['system']['ros2']['namespace']
            nav.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('warehouse_pathfinding'), 'launch', 'beams.launch.py')),
                launch_arguments={'robots': ns}.items()))
        actions.append(TimerAction(period=float(cfg('nav_delay')), actions=nav))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='clearpath', choices=list(WORLDS)),
        DeclareLaunchArgument('nav', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('beams', default_value='false', choices=['true', 'false'],
                              description='With nav: open RViz showing the lidar beams'),
        DeclareLaunchArgument('mission', default_value='true', choices=['true', 'false'],
                              description='Start mission_manager (our worlds only)'),
        DeclareLaunchArgument('setup_path', default_value='/root/clearpath/',
                              description='Directory containing robot.yaml'),
        # Empty = the world's default spawn (pickup zone A in our worlds).
        DeclareLaunchArgument('x', default_value=''),
        DeclareLaunchArgument('y', default_value=''),
        DeclareLaunchArgument('z', default_value='0.15'),
        DeclareLaunchArgument('yaw', default_value=''),
        DeclareLaunchArgument('nav_delay', default_value='15.0',
                              description='Seconds to wait for Gazebo and the robot before nav starts'),
        OpaqueFunction(function=_launch),
    ])
