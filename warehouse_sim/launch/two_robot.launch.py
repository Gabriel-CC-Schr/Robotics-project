from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    clearpath_launch = Path(
        get_package_share_directory("clearpath_gz")
    ) / "launch"

    world = LaunchConfiguration("world")
    setup1 = LaunchConfiguration("setup_path_1")
    setup2 = LaunchConfiguration("setup_path_2")

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(clearpath_launch / "gz_sim.launch.py")
        ),
        launch_arguments={
            "world": world,
            "setup_path": setup1,
        }.items(),
    )

    robot1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(clearpath_launch / "robot_spawn.launch.py")
        ),
        launch_arguments={
            "world": world,
            "setup_path": setup1,
            "use_sim_time": "true",
            "rviz": "false",
            "generate": "false",
            "x": LaunchConfiguration("x1"),
            "y": LaunchConfiguration("y1"),
            "z": LaunchConfiguration("z"),
            "yaw": LaunchConfiguration("yaw1"),
        }.items(),
    )

    robot2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(clearpath_launch / "robot_spawn.launch.py")
        ),
        launch_arguments={
            "world": world,
            "setup_path": setup2,
            "use_sim_time": "true",
            "rviz": "false",
            "generate": "false",
            "x": LaunchConfiguration("x2"),
            "y": LaunchConfiguration("y2"),
            "z": LaunchConfiguration("z"),
            "yaw": LaunchConfiguration("yaw2"),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="warehouse"),
        DeclareLaunchArgument(
            "setup_path_1",
            default_value="/root/clearpath1/",
        ),
        DeclareLaunchArgument(
            "setup_path_2",
            default_value="/root/clearpath2/",
        ),
        DeclareLaunchArgument("x1", default_value="0.0"),
        DeclareLaunchArgument("y1", default_value="0.0"),
        DeclareLaunchArgument("yaw1", default_value="0.0"),
        DeclareLaunchArgument("x2", default_value="2.0"),
        DeclareLaunchArgument("y2", default_value="0.0"),
        DeclareLaunchArgument("yaw2", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.15"),
        gz_sim,
        robot1,
        robot2,
    ])
