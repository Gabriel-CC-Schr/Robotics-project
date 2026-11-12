"""Everything in one command: sim, then (after Gazebo settles) nav + mission.

ros2 launch warehouse_bringup demo.launch.py world:=warehouse_obstacle_demo
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('warehouse_bringup'), 'launch')
    world = DeclareLaunchArgument('world', default_value='warehouse')
    delay = DeclareLaunchArgument('nav_delay', default_value='20.0',
                                  description='seconds to wait for Gazebo + spawn')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'sim.launch.py')),
        launch_arguments={'world': LaunchConfiguration('world')}.items())
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'nav.launch.py')))
    return LaunchDescription([world, delay, sim,
                              TimerAction(period=LaunchConfiguration('nav_delay'),
                                          actions=[nav])])
