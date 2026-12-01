"""beam_viewer: relay each robot's lidar and TF so ONE RViz window can show
every robot's beams at once. For illustration only; navigation never uses it.

Each robot publishes the same frame names (base_link, odom, lidar3d_0_laser)
on its own /<ns>/tf. RViz has a single TF tree, so this node renames every
frame except `map` to `<ns>/<frame>` and republishes:

  /beam_viewer/tf, /beam_viewer/tf_static     merged, prefixed TF
  /beam_viewer/<ns>/points                    3D point cloud (all 16 beams)
  /beam_viewer/<ns>/flat_scan                 the 2D scan navigation uses
  /beam_viewer/<ns>/rays                      lines from the sensor to the hits

Parameters: robots (namespaces), ray_every (draw every Nth beam),
ray_rate (Hz), sensor_height (m above base_link).
"""
import math

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import ColorRGBA
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker

SHARED_FRAMES = {'map'}
RAY_COLOURS = [(1.0, 0.25, 0.2), (0.2, 0.6, 1.0), (0.3, 0.9, 0.3), (1.0, 0.8, 0.1)]


def prefixed(ns, frame):
    frame = frame.lstrip('/')
    return frame if frame in SHARED_FRAMES or frame.startswith(ns + '/') else f'{ns}/{frame}'


class BeamViewer(Node):
    def __init__(self):
        super().__init__('beam_viewer')
        robots = self.declare_parameter('robots', ['r100_0000']).value
        self.ray_every = max(1, int(self.declare_parameter('ray_every', 6).value))
        self.ray_period = 1.0 / float(self.declare_parameter('ray_rate', 5.0).value)
        self.sensor_height = float(self.declare_parameter('sensor_height', 0.4).value)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.tf_pub = self.create_publisher(TFMessage, '/beam_viewer/tf', 100)
        self.static_pub = self.create_publisher(TFMessage, '/beam_viewer/tf_static', latched)
        self.static = {}            # child frame -> TransformStamped
        self.last_ray = {}
        self.out = {}
        for index, ns in enumerate(robots):
            self.out[ns] = (
                self.create_publisher(PointCloud2, f'/beam_viewer/{ns}/points', 5),
                self.create_publisher(LaserScan, f'/beam_viewer/{ns}/flat_scan', 5),
                self.create_publisher(Marker, f'/beam_viewer/{ns}/rays', 5),
            )
            colour = RAY_COLOURS[index % len(RAY_COLOURS)]
            self.create_subscription(TFMessage, f'/{ns}/tf',
                                     lambda m, ns=ns: self.on_tf(ns, m, False), 100)
            self.create_subscription(TFMessage, f'/{ns}/tf_static',
                                     lambda m, ns=ns: self.on_tf(ns, m, True), latched)
            self.create_subscription(PointCloud2, f'/{ns}/sensors/lidar3d_0/points',
                                     lambda m, ns=ns: self.on_points(ns, m), qos_profile_sensor_data)
            self.create_subscription(LaserScan, f'/{ns}/sensors/lidar3d_0/flat_scan',
                                     lambda m, ns=ns, c=colour: self.on_scan(ns, m, c),
                                     qos_profile_sensor_data)
        self.get_logger().info(f'Showing lidar beams for: {", ".join(robots)}')

    def on_tf(self, ns, msg, static):
        for t in msg.transforms:
            t.header.frame_id = prefixed(ns, t.header.frame_id)
            t.child_frame_id = prefixed(ns, t.child_frame_id)
        if static:
            # A latched topic keeps only the last message, so always resend all.
            for t in msg.transforms:
                self.static[t.child_frame_id] = t
            self.static_pub.publish(TFMessage(transforms=list(self.static.values())))
        else:
            self.tf_pub.publish(msg)

    def on_points(self, ns, msg):
        msg.header.frame_id = prefixed(ns, msg.header.frame_id)
        self.out[ns][0].publish(msg)

    def on_scan(self, ns, msg, colour):
        msg.header.frame_id = prefixed(ns, msg.header.frame_id)
        self.out[ns][1].publish(msg)
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_ray.get(ns, -1e9) < self.ray_period:
            return
        self.last_ray[ns] = now
        rays = Marker(header=msg.header, ns='rays', id=0, type=Marker.LINE_LIST,
                      action=Marker.ADD)
        rays.scale.x = 0.015
        rays.color = ColorRGBA(r=colour[0], g=colour[1], b=colour[2], a=0.55)
        rays.pose.orientation.w = 1.0
        origin = Point(x=0.0, y=0.0, z=self.sensor_height)
        for i in range(0, len(msg.ranges), self.ray_every):
            r = msg.ranges[i]
            if not (math.isfinite(r) and msg.range_min <= r <= msg.range_max):
                continue
            a = msg.angle_min + i * msg.angle_increment
            rays.points += [origin, Point(x=r * math.cos(a), y=r * math.sin(a), z=self.sensor_height)]
        self.out[ns][2].publish(rays)


def main():
    rclpy.init()
    node = BeamViewer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
