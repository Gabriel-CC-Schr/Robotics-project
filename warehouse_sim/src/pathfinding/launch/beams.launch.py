"""Show the robots' lidar beams in RViz, for illustration only.

ros2 launch warehouse_pathfinding beams.launch.py robots:=r100_0000,r100_0001

Starts beam_viewer, which merges every robot's TF and lidar under prefixed
frame names, plus an RViz window showing for each robot:
  * the 3D point cloud, coloured by height (every Velodyne beam hit)
  * the flattened 2D scan navigation uses (white dots)
  * rays from the sensor to the flattened hits, one colour per robot
  * its planned path
Needs navigation (AMCL's map frame) to be running.
"""
import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROBOT_COLOURS = ['255; 64; 51', '51; 153; 255', '77; 230; 77', '255; 204; 26']


def _robot_displays(ns, colour):
    return f"""
    - Class: rviz_default_plugins/RobotModel
      Name: {ns} robot
      Enabled: true
      Description Source: Topic
      Description Topic:
        Value: /{ns}/robot_description
        Durability Policy: Transient Local
        Reliability Policy: Reliable
        Depth: 1
      TF Prefix: {ns}
      Visual Enabled: true
      Collision Enabled: false
    - Class: rviz_default_plugins/PointCloud2
      Name: {ns} 3D lidar points
      Enabled: true
      Topic:
        Value: /beam_viewer/{ns}/points
        Reliability Policy: Best Effort
        Durability Policy: Volatile
        Depth: 5
      Style: Points
      Size (Pixels): 2
      Color Transformer: AxisColor
      Axis: Z
      Autocompute Value Bounds: false
      Min Value: 0.0
      Max Value: 2.5
      Use Fixed Frame: true
      Decay Time: 0
      Alpha: 1
    - Class: rviz_default_plugins/Marker
      Name: {ns} rays
      Enabled: true
      Topic:
        Value: /beam_viewer/{ns}/rays
        Reliability Policy: Best Effort
        Durability Policy: Volatile
        Depth: 5
    - Class: rviz_default_plugins/LaserScan
      Name: {ns} flat scan (used by navigation)
      Enabled: true
      Topic:
        Value: /beam_viewer/{ns}/flat_scan
        Reliability Policy: Best Effort
        Durability Policy: Volatile
        Depth: 5
      Style: Points
      Size (Pixels): 4
      Color Transformer: FlatColor
      Color: 255; 255; 255
      Alpha: 1
      Decay Time: 0
    - Class: rviz_default_plugins/Path
      Name: {ns} plan
      Enabled: true
      Topic:
        Value: /{ns}/plan
        Durability Policy: Transient Local
        Reliability Policy: Reliable
        Depth: 1
      Color: {colour}
      Line Style: Billboards
      Line Width: 0.06"""


def rviz_config(robots):
    displays = ''.join(_robot_displays(ns, ROBOT_COLOURS[i % len(ROBOT_COLOURS)])
                       for i, ns in enumerate(robots))
    return f"""Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Enabled: true
  Name: root
  Displays:
    - Class: rviz_default_plugins/Grid
      Name: Grid
      Enabled: false
    - Class: rviz_default_plugins/Map
      Name: Map
      Enabled: true
      Topic:
        Value: /{robots[0]}/map
        Durability Policy: Transient Local
        Reliability Policy: Reliable
        Depth: 1
      Color Scheme: map
      Alpha: 0.6
      Draw Behind: true{displays}
  Global Options:
    Fixed Frame: map
    Background Color: 30; 30; 36
    Frame Rate: 30
  Tools:
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Name: Current View
      Target Frame: map
      Focal Point:
        X: 0
        Y: 0
        Z: 0
      Distance: 22
      Pitch: 0.9
      Yaw: 4.2
    Saved: ~
Window Geometry:
  Width: 1280
  Height: 800
  Displays:
    collapsed: false
"""


def _nodes(context):
    robots = [r.strip() for r in LaunchConfiguration('robots').perform(context).split(',') if r.strip()]
    fd, path = tempfile.mkstemp(prefix='beams_', suffix='.rviz')
    with os.fdopen(fd, 'w') as f:
        f.write(rviz_config(robots))
    tf = [('/tf', '/beam_viewer/tf'), ('/tf_static', '/beam_viewer/tf_static')]
    return [
        Node(package='warehouse_pathfinding', executable='beam_viewer', output='screen',
             parameters=[{'use_sim_time': True, 'robots': robots}]),
        Node(package='rviz2', executable='rviz2', name='beams_rviz', output='log',
             arguments=['-d', path], remappings=tf,
             parameters=[{'use_sim_time': True}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='r100_0000',
                              description='Comma-separated robot namespaces'),
        OpaqueFunction(function=_nodes),
    ])
