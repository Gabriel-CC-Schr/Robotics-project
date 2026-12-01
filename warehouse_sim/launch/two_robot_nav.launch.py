"""Two Ridgebacks in the project world, each with AMCL and the custom pathfinder.

This does not start the full Nav2 navigation stack. Startup delay only staggers
process creation; the pathfinder waits for a map, fresh scan and valid TF.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim_dir = Path(__file__).resolve().parents[1]
    cfg = LaunchConfiguration
    arguments = [
        DeclareLaunchArgument("world", default_value=str(sim_dir / "worlds/clearpath_warehouse")),
        DeclareLaunchArgument("world_name", default_value="warehouse"),
        DeclareLaunchArgument("map", default_value=str(sim_dir / "maps/warehouse_map_clean.yaml")),
        DeclareLaunchArgument("setup_path_1", default_value=str(Path.home() / "clearpath1") + "/"),
        DeclareLaunchArgument("setup_path_2", default_value=str(Path.home() / "clearpath2") + "/"),
        DeclareLaunchArgument("generate", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("x1", default_value="0.0"),
        DeclareLaunchArgument("y1", default_value="0.0"),
        DeclareLaunchArgument("yaw1", default_value="0.0"),
        DeclareLaunchArgument("x2", default_value="2.0"),
        DeclareLaunchArgument("y2", default_value="0.0"),
        DeclareLaunchArgument("yaw2", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.15"),
        DeclareLaunchArgument("nav_delay", default_value="20.0"),
        DeclareLaunchArgument("mission", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("beams", default_value="false", choices=["true", "false"],
                              description="Open RViz showing the lidar beams (illustration)"),
    ]
    base_launch = GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(sim_dir / "launch/two_robot.launch.py")),
        launch_arguments={name: cfg(name) for name in (
            "world", "world_name", "setup_path_1", "setup_path_2",
            "x1", "y1", "yaw1", "x2", "y2", "yaw2", "z", "generate"
        )}.items(),
    )])
    pathfinding_launch = str(Path(get_package_share_directory("warehouse_pathfinding"))
                             / "launch/pathfinding.launch.py")
    navigation = []
    for index in (1, 2):
        navigation.append(GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(pathfinding_launch),
            launch_arguments={
                "world": "clearpath",
                "map": cfg("map"),
                "setup_path": cfg(f"setup_path_{index}"),
                "x": cfg(f"x{index}"),
                "y": cfg(f"y{index}"),
                "yaw": cfg(f"yaw{index}"),
                "mission": cfg("mission"),
            }.items(),
        )]))
    navigation.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory("warehouse_pathfinding"))
                                          / "launch/beams.launch.py")),
        launch_arguments={"robots": "r100_0000,r100_0001"}.items(),
        condition=IfCondition(cfg("beams"))))
    return LaunchDescription(arguments + [
        base_launch, TimerAction(period=cfg("nav_delay"), actions=navigation),
    ])
