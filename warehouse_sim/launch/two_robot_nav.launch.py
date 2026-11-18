from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            "/warehouse_sim/launch/two_robot.launch.py"
        ),
        launch_arguments={
            "world": "warehouse",
            "setup_path_1": "/root/clearpath1/",
            "setup_path_2": "/root/clearpath2/",
            "x1": "0.0",
            "y1": "0.0",
            "yaw1": "0.0",
            "x2": "2.0",
            "y2": "0.0",
            "yaw2": "0.0",
            "z": "0.15",
        }.items(),
    )

    pathfinding_share = get_package_share_directory(
        "warehouse_pathfinding"
    )

    pathfinding_launch = (
        pathfinding_share + "/launch/pathfinding.launch.py"
    )

    robot1_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(pathfinding_launch),
        launch_arguments={
            "world": "clearpath",
            "map": "/warehouse_sim/maps/warehouse_map_clean.yaml",
            "setup_path": "/root/clearpath1/",
            "x": "0.0",
            "y": "0.0",
            "yaw": "0.0",
            "mission": "false",
        }.items(),
    )

    robot2_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(pathfinding_launch),
        launch_arguments={
            "world": "clearpath",
            "map": "/warehouse_sim/maps/warehouse_map_clean.yaml",
            "setup_path": "/root/clearpath2/",
            "x": "2.0",
            "y": "0.0",
            "yaw": "0.0",
            "mission": "false",
        }.items(),
    )

    return LaunchDescription([
        base_launch,
        TimerAction(
            period=20.0,
            actions=[
                robot1_navigation,
                robot2_navigation,
            ],
        ),
    ])
