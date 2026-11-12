
from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    # Find our warehouse_sim directory
    project_dir = Path(__file__).resolve().parents[1]

    # Hazard mask YAML
    mask_yaml = str(
        project_dir / "maps" / "hazard_keepout.yaml"
    )

    # Mask map server
    mask_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="mask_server",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "yaml_filename": mask_yaml,
            "topic_name": "keepout_filter_mask"
        }]
    )

    # Filter information server
    filter_info_server = Node(
        package="nav2_map_server",
        executable="costmap_filter_info_server",
        name="costmap_filter_info_server",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "type": 0,
            "filter_info_topic": "/costmap_filter_info",
            "mask_topic": "/keepout_filter_mask",
            "base": 0.0,
            "multiplier": 1.0
        }]
    )

    # Automatically configure and activate both servers
    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_keepout",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "autostart": True,
            "node_names": [
                "mask_server",
                "costmap_filter_info_server"
            ]
        }]
    )

    return LaunchDescription([
        mask_server,
        filter_info_server,
        lifecycle_manager
    ])
