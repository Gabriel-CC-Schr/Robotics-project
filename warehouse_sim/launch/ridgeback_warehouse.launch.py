"""Spawn the Clearpath robot from config/robot.yaml in one of our warehouse worlds.

clearpath_gz's simulation.launch.py only accepts its own world names and
overwrites GZ_SIM_RESOURCE_PATH, so our world is passed to gz_sim.launch.py
as an absolute path instead, and the robot is spawned separately.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

WORLDS_DIR = str(Path(__file__).resolve().parents[1] / 'src' / 'other_worlds' / 'worlds')
# <world name="..."> inside both warehouse SDF files.
SDF_WORLD_NAME = 'warehouse'


def generate_launch_description():
    clearpath_launch = Path(get_package_share_directory('clearpath_gz')) / 'launch'
    setup_path = LaunchConfiguration('setup_path')

    args = [
        DeclareLaunchArgument('world', default_value='warehouse_obstacle_demo',
                              choices=['warehouse', 'warehouse_obstacle_demo'],
                              description='SDF file in warehouse_sim/src/other_worlds/worlds (without .sdf)'),
        DeclareLaunchArgument('setup_path', default_value='/root/clearpath/',
                              description='Directory containing robot.yaml'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        # Default spawn: pickup zone A, facing the delivery zone. The map
        # centre is blocked by the cart in warehouse_obstacle_demo.
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='-7.65'),
        DeclareLaunchArgument('z', default_value='0.15'),
        DeclareLaunchArgument('yaw', default_value='1.5708'),
    ]

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(clearpath_launch / 'gz_sim.launch.py')),
        # gz_sim.launch.py appends ".sdf" to this value.
        launch_arguments=[
            ('world', PathJoinSubstitution([WORLDS_DIR, LaunchConfiguration('world')])),
            ('setup_path', setup_path),
        ],
    )

    robot_spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(clearpath_launch / 'robot_spawn.launch.py')),
        launch_arguments=[
            # <world name> equals the file name for both worlds now.
            ('world', LaunchConfiguration('world')),
            ('setup_path', setup_path),
            ('use_sim_time', 'true'),
            ('rviz', LaunchConfiguration('rviz')),
            ('x', LaunchConfiguration('x')),
            ('y', LaunchConfiguration('y')),
            ('z', LaunchConfiguration('z')),
            ('yaw', LaunchConfiguration('yaw')),
        ],
    )

    return LaunchDescription(args + [gz_sim, robot_spawn])
