"""Gazebo + Ridgeback in a warehouse world.

ros2 launch warehouse_bringup sim.launch.py world:=warehouse_obstacle_demo

clearpath_gz writes generated URDF/config files next to robot.yaml, so the
packaged robot.yaml is copied into a writable setup_path before launching.
"""
import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _prepare_setup_path(context):
    src = LaunchConfiguration('robot_config').perform(context)
    dst = LaunchConfiguration('setup_path').perform(context)
    os.makedirs(dst, exist_ok=True)
    shutil.copy(src, os.path.join(dst, 'robot.yaml'))
    return []


def generate_launch_description():
    bringup = get_package_share_directory('warehouse_bringup')
    worlds = os.path.join(get_package_share_directory('warehouse_gazebo'), 'worlds')
    clearpath_gz = get_package_share_directory('clearpath_gz')

    args = [
        DeclareLaunchArgument('world', default_value='warehouse',
                              description='warehouse | warehouse_obstacle_demo'),
        DeclareLaunchArgument('robot_config',
                              default_value=os.path.join(bringup, 'config', 'robot.yaml')),
        # Trailing slash matters: clearpath concatenates file names onto it.
        DeclareLaunchArgument('setup_path',
                              default_value=os.path.expanduser('~/clearpath/')),
        # Spawn south of the racks, facing north. NOT the origin: in the
        # obstacle world the red cart sits at (0, 0).
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='-5.5'),
        DeclareLaunchArgument('yaw', default_value='1.5708'),
        DeclareLaunchArgument('rviz', default_value='false'),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(clearpath_gz, 'launch', 'simulation.launch.py')),
        launch_arguments={
            'setup_path': LaunchConfiguration('setup_path'),
            'world': LaunchConfiguration('world'),
            'x': LaunchConfiguration('x'),
            'y': LaunchConfiguration('y'),
            'yaw': LaunchConfiguration('yaw'),
            'rviz': LaunchConfiguration('rviz'),
        }.items())

    return LaunchDescription(args + [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', worlds),
        OpaqueFunction(function=_prepare_setup_path),
        sim,
    ])
