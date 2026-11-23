from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    clearpath_launch = Path(
        get_package_share_directory("clearpath_gz")
    ) / "launch"

    world = LaunchConfiguration("world")
    world_name = LaunchConfiguration("world_name")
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
            "world": world_name,
            "setup_path": setup1,
            "use_sim_time": "true",
            "rviz": "false",
            "generate": LaunchConfiguration("generate"),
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
            "world": world_name,
            "setup_path": setup2,
            "use_sim_time": "true",
            "rviz": "false",
            "generate": LaunchConfiguration("generate"),
            "x": LaunchConfiguration("x2"),
            "y": LaunchConfiguration("y2"),
            "z": LaunchConfiguration("z"),
            "yaw": LaunchConfiguration("yaw2"),
        }.items(),
    )

    return LaunchDescription([
        # Gazebo takes a file stem; spawning/bridging takes the SDF world name.
        DeclareLaunchArgument("world", default_value=str(
            Path(__file__).resolve().parents[1] / "worlds/clearpath_warehouse")),
        DeclareLaunchArgument("world_name", default_value="warehouse"),
        DeclareLaunchArgument(
            "setup_path_1",
            default_value=str(Path.home() / "clearpath1") + "/",
        ),
        DeclareLaunchArgument(
            "setup_path_2",
            default_value=str(Path.home() / "clearpath2") + "/",
        ),
        DeclareLaunchArgument("generate", default_value="true", choices=["true", "false"],
                              description="Generate each robot's Clearpath files before spawning"),
        DeclareLaunchArgument("x1", default_value="0.0"),
        DeclareLaunchArgument("y1", default_value="0.0"),
        DeclareLaunchArgument("yaw1", default_value="0.0"),
        DeclareLaunchArgument("x2", default_value="2.0"),
        DeclareLaunchArgument("y2", default_value="0.0"),
        DeclareLaunchArgument("yaw2", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.15"),
        GroupAction([gz_sim]),
        GroupAction([robot1]),
        GroupAction([robot2]),
    ])
