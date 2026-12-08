"""pathfinder: A* path planning + path following, with blackout zones.

A drop-in replacement for Nav2's navigate_to_pose: it serves the same action
(nav2_msgs/action/NavigateToPose), so warehouse_mission's mission_manager and
`ros2 action send_goal` work unchanged. Runs in the robot namespace
(/r100_0000), so all names below are relative.

Inputs
  map                       nav_msgs/OccupancyGrid  (map_server, from localization)
  sensors/lidar3d_0/flat_scan  sensor_msgs/LaserScan (live obstacles + safety stop;
                            the 3D lidar cloud flattened by pointcloud_to_laserscan)
  tf  map -> base_link      (AMCL)
  goal_pose                 geometry_msgs/PoseStamped (RViz "2D Goal Pose" button)
Outputs
  cmd_vel                   geometry_msgs/TwistStamped
  plan                      nav_msgs/Path
  blackout_zones            visualization_msgs/MarkerArray
  pathfinding/costmap       nav_msgs/OccupancyGrid  (what the planner sees)
  initialpose               geometry_msgs/PoseWithCovarianceStamped (once, optional)
Action server
  navigate_to_pose          nav2_msgs/action/NavigateToPose
"""
import json
import math
import threading
import time

import numpy as np
import rclpy

from geometry_msgs.msg import (Point, PoseStamped, PoseWithCovarianceStamped,
                               TwistStamped)
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data)

from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .planner import (GridMap, build_cost_grid, densify, downsample_occupancy,
                      path_length, plan)
from .zones import load_zones
from .speed_zones import load_speed_zones, speed_limit_at


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lim):
    return max(-lim, min(lim, v))


def filter_cloud(xy, z, min_z, max_z, self_box):
    """Velodyne points worth treating as obstacles: inside the height band and
    not on the robot itself. xy (N x 2) and z (N) are in base_link. Returns a mask."""
    hx, hy = self_box
    in_band = (z > min_z) & (z < max_z)
    outside_body = (np.abs(xy[:, 0]) > hx) | (np.abs(xy[:, 1]) > hy)
    return in_band & outside_body


class Pathfinder(Node):
    def __init__(self):
        super().__init__('pathfinder')
        p = self.declare_parameter
        p('world', 'ours')                      # key in the zones file
        p('zones_file', '')
        p('speed_zones_file', '')
        p('speed_zones_enabled', True)
        p('map_frame', 'map')
        p('base_frame', 'base_link')
        p('plan_resolution', 0.10)              # m; map is max-pooled to this
        p('robot_radius', 0.45)                 # m; centre may not get closer to obstacles
        p('safety_margin', 0.60)                # m; extra soft cost band beyond robot_radius
        p('unknown_is_free', False)
        p('holonomic', True)                    # Ridgeback can strafe
        p('max_linear_speed', 0.5)
        p('max_angular_speed', 1.0)
        p('lookahead', 0.6)
        p('xy_goal_tolerance', 0.15)
        p('yaw_goal_tolerance', 0.15)
        p('scan_topic', 'sensors/lidar3d_0/flat_scan')
        p('stop_distance', 0.55)                # m from base_link: lidar safety stop
        # Half length/width (m) of a box around base_link whose lidar hits are
        # dropped: the simulated lidar is 360 deg and sees the robot's own body.
        p('self_filter', [0.45, 0.40])
        # Lidar hits farther than this are not used for PLANNING (they still
        # trigger replans/safety stops when the robot gets near them). Far hits
        # are the ones most often misplaced by a small localization error.
        p('lidar_plan_range', 4.0)
        p('obstacle_check_ahead', 2.5)          # m of path checked against the lidar
        p('replan_timeout', 20.0)               # s without a valid path -> abort
        p('progress_timeout', 30.0)             # s without measurable motion -> abort
        p('progress_distance', 0.10)            # m needed to reset progress deadline
        p('progress_yaw', 0.15)                 # rad; allow turning in place
        p('control_rate', 10.0)
        p('sensor_timeout', 1.0)                # seconds; stop on stale scan or TF
        p('publish_initial_pose', False)
        p('initial_pose', [0.0, 0.0, 0.0])
        # Velodyne (3D lidar): points between cloud_min_z and cloud_max_z above
        # base_link are flattened to 2D and used exactly like 2D lidar hits.
        p('use_cloud', True)
        p('cloud_topic', 'sensors/lidar3d_0/points')
        p('cloud_min_z', 0.10)  # m; drops the floor. Tune by viewing the cloud in RViz
        p('cloud_max_z', 1.80)  # m; ignores the ceiling and high racking
        # Unexpected obstacles (people, the other robot): stop, wait this long for
        # them to move, then replan around them. Give each robot a different value
        # so two robots that meet do not both detour at the same moment.
        p('block_wait', 2.0)  # s
        p('blocked_timeout', 60.0)  # s blocked in total before the goal fails
        # Lifecycle nodes the watchdog activates if localization bringup stalls
        # (a lost change_state reply leaves nav2's lifecycle_manager waiting forever).
        p('localization_nodes', ['map_server', 'amcl'])
        p('localization_watchdog', 20.0)        # s after start; 0 disables
        self.P = lambda name: self.get_parameter(name).value

        self.zones = load_zones(self.P('zones_file'), self.P('world'))
        self.get_logger().info(
            f'{len(self.zones)} blackout zone(s) for world "{self.P("world")}": '
            + ', '.join(z.name for z in self.zones))
        self.speed_zones = load_speed_zones(self.P('speed_zones_file'), self.P('world'))
        self.speed_zone_status = None
        self.get_logger().info(
            f'{len(self.speed_zones)} speed zone(s): '
            + ', '.join(f'{z.name} ({z.max_speed:.2f} m/s)' for z in self.speed_zones))

        self.lock = threading.Lock()
        self.grid = None          # GridMap at plan resolution
        self.static_cost = None
        self.scan_xy = np.zeros((0, 2))   # latest lidar hits, map frame
        self.scan_robot = np.zeros((0, 2))  # latest lidar hits, base frame
        self.scan_received = None
        self.scan_stamp = None
        self.cloud_xy = np.zeros((0, 2))  # latest Velodyne hits, map frame
        self.cloud_robot = np.zeros((0, 2))  # latest Velodyne hits, base frame
        self.cloud_received = None
        self.state = self.state_reason = None  # published on nav_state
        self.active = False

        cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched, callback_group=cb)
        self.create_subscription(LaserScan, self.P('scan_topic'), self.on_scan,
                                 qos_profile_sensor_data, callback_group=cb)
        if self.P('use_cloud'):
            self.create_subscription(PointCloud2, self.P('cloud_topic'), self.on_cloud,
                                     qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(PoseStamped, 'goal_pose', self.on_rviz_goal, 10, callback_group=cb)
        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, 'plan', latched)
        self.zone_pub = self.create_publisher(MarkerArray, 'blackout_zones', latched)
        self.speed_marker_pub = self.create_publisher(MarkerArray, 'speed_zones', latched)
        self.speed_status_pub = self.create_publisher(String, 'speed_zone_status', latched)
        self.cost_pub = self.create_publisher(OccupancyGrid, 'pathfinding/costmap', latched)
        # What this robot is doing (IDLE, MOVING, BLOCKED, REPLANNING, FAILED), as
        # JSON {state, reason}; the fleet dispatcher shows it in /fleet/status.
        self.state_pub = self.create_publisher(String, 'nav_state', latched)
        self.set_state('IDLE')

        self.server = ActionServer(self, NavigateToPose, 'navigate_to_pose', self.execute,
                                   goal_callback=self.on_goal,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=cb)
        self.self_client = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=cb)

        if self.P('publish_initial_pose'):
            self.init_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
            self.init_timer = self.create_timer(2.0, self.publish_initial_pose, callback_group=cb)
        self.create_timer(2.0, self.publish_zones, callback_group=cb)
        if self.P('localization_watchdog') > 0:
            self.watchdog_start = time.time()
            self.watchdog_cb = ReentrantCallbackGroup()
            self.watchdog_timer = self.create_timer(5.0, self.localization_watchdog,
                                                    callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info('Waiting for the map...')

    # ------------------------------------------------------------- inputs
    def on_map(self, msg):
        info = msg.info
        fine = np.array(msg.data, dtype=np.int8).reshape(info.height, info.width)
        factor = max(1, int(round(self.P('plan_resolution') / info.resolution)))
        grid = GridMap(downsample_occupancy(fine, factor), info.resolution * factor,
                       info.origin.position.x, info.origin.position.y)
        t0 = time.time()
        cost = self.make_cost(grid)
        with self.lock:
            self.grid, self.static_cost = grid, cost
        self.get_logger().info(
            f'Map {info.width}x{info.height} @ {info.resolution:.3f} m -> planning grid '
            f'{grid.shape[1]}x{grid.shape[0]} @ {grid.res:.2f} m ({time.time() - t0:.2f}s)')
        self.publish_costmap(grid, cost)

    def make_cost(self, grid, extra=None):
        return build_cost_grid(grid, self.zones, extra_obstacles=extra,
                               robot_radius=self.P('robot_radius'),
                               safety_margin=self.P('safety_margin'),
                               unknown_is_free=self.P('unknown_is_free'))

    def on_scan(self, msg):
        if not msg.ranges:
            return
        r = np.asarray(msg.ranges, dtype=np.float32)
        # +inf is a valid no-return beam. NaN/negative-only scans carry no
        # evidence that the surroundings are clear and must not refresh health.
        usable = np.isposinf(r) | (np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max))
        if not usable.any():
            return
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > msg.range_min) & (r < min(msg.range_max, 8.0))
        r, a = r[ok], a[ok]
        pts = np.stack([r * np.cos(a), r * np.sin(a)], axis=1)
        try:
            stamp = Time.from_msg(msg.header.stamp)
            # TF can arrive just after the scan on a separate subscription.
            t_base = self.tf_buffer.lookup_transform(self.P('base_frame'), msg.header.frame_id, stamp,
                                                     timeout=Duration(seconds=0.1))
            t_map = self.tf_buffer.lookup_transform(self.P('map_frame'), msg.header.frame_id, stamp,
                                                    timeout=Duration(seconds=0.1))
        except TransformException:
            return
        robot = self._apply(t_base, pts)
        hx, hy = self.P('self_filter')
        outside = (np.abs(robot[:, 0]) > hx) | (np.abs(robot[:, 1]) > hy)
        with self.lock:
            self.scan_robot = robot[outside]
            self.scan_xy = self._apply(t_map, pts[outside])
            self.scan_stamp = stamp
            self.scan_received = time.monotonic()

    def on_cloud(self, msg):
        """Velodyne PointCloud2 -> 2D obstacle points, like on_scan does for the 2D lidar."""
        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if xyz.size == 0:
            return
        xyz = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
        try:
            stamp = Time.from_msg(msg.header.stamp)
            t_base = self.tf_buffer.lookup_transform(self.P('base_frame'), msg.header.frame_id, stamp,
                                                     timeout=Duration(seconds=0.1))
            t_map = self.tf_buffer.lookup_transform(self.P('map_frame'), msg.header.frame_id, stamp,
                                                    timeout=Duration(seconds=0.1))
        except TransformException:
            return
        base_xy = self._apply(t_base, xyz[:, :2])
        # The Velodyne is mounted level (rpy 0 in robot.yaml): height is just an offset.
        base_z = xyz[:, 2] + t_base.transform.translation.z
        keep = filter_cloud(base_xy, base_z, self.P('cloud_min_z'), self.P('cloud_max_z'),
                            self.P('self_filter'))
        base_xy, sensor_xy = base_xy[keep], xyz[keep, :2]
        if len(base_xy):
            # One point per 5 cm cell: a VLP-16 gives ~30k points, this keeps checks fast.
            _, first = np.unique(np.round(base_xy / 0.05).astype(np.int64), axis=0, return_index=True)
            base_xy, sensor_xy = base_xy[first], sensor_xy[first]
        with self.lock:
            self.cloud_robot = base_xy
            self.cloud_xy = self._apply(t_map, sensor_xy)
            self.cloud_received = time.monotonic()

    def obstacles(self, frame):
        """2D lidar hits plus fresh Velodyne hits, in the 'map' or 'robot' frame.
        A stale or missing Velodyne is ignored: the 2D lidar alone still works."""
        with self.lock:
            scan = self.scan_xy if frame == 'map' else self.scan_robot
            cloud = self.cloud_xy if frame == 'map' else self.cloud_robot
            received = self.cloud_received
        if received is None or not len(cloud) or time.monotonic() - received > self.P('sensor_timeout'):
            return scan
        return np.vstack([scan, cloud])

    def set_state(self, state, reason=''):
        """Publish what this robot is doing (latched) for the fleet dispatcher."""
        if (state, reason) == (self.state, self.state_reason):
            return
        self.state, self.state_reason = state, reason
        self.state_pub.publish(String(data=json.dumps({'state': state, 'reason': reason})))
        self.get_logger().info(f'State: {state}' + (f' ({reason})' if reason else ''))

    @staticmethod
    def _apply(tf, pts):
        tr, q = tf.transform.translation, tf.transform.rotation
        yaw = yaw_of(q)
        c, s = math.cos(yaw), math.sin(yaw)
        x = c * pts[:, 0] - s * pts[:, 1] + tr.x
        y = s * pts[:, 0] + c * pts[:, 1] + tr.y
        return np.stack([x, y], axis=1)

    def on_rviz_goal(self, msg):
        if not self.self_client.wait_for_server(timeout_sec=1.0):
            return
        self.get_logger().info('Goal from RViz')
        self.self_client.send_goal_async(NavigateToPose.Goal(pose=msg))

    # ------------------------------------------------------------- watchdog
    def _call(self, srv_type, name, request, timeout=5.0):
        client = self.create_client(srv_type, name, callback_group=self.watchdog_cb)
        try:
            if not client.wait_for_service(timeout_sec=timeout):
                return None
            future = client.call_async(request)
            end = time.time() + timeout
            while not future.done() and time.time() < end:
                time.sleep(0.05)
            return future.result() if future.done() else None
        finally:
            self.destroy_client(client)

    def localization_watchdog(self):
        if time.time() - self.watchdog_start < self.P('localization_watchdog'):
            return
        if self.grid is not None and self.robot_pose() is not None:
            self.get_logger().info('Localization is up')
            self.watchdog_timer.cancel()
            return
        steps = {State.PRIMARY_STATE_UNCONFIGURED: Transition.TRANSITION_CONFIGURE,
                 State.PRIMARY_STATE_INACTIVE: Transition.TRANSITION_ACTIVATE}
        for node in self.P('localization_nodes'):
            for _ in range(2):      # unconfigured -> inactive -> active
                state = self._call(GetState, f'{node}/get_state', GetState.Request())
                if state is None or state.current_state.id not in steps:
                    break
                self.get_logger().warn(
                    f'Localization bringup stalled: {node} is {state.current_state.label}, '
                    'moving it on')
                req = ChangeState.Request()
                req.transition.id = steps[state.current_state.id]
                self._call(ChangeState, f'{node}/change_state', req, timeout=15.0)

    # ------------------------------------------------------------- helpers
    def scan_is_fresh(self):
        with self.lock:
            received, stamp = self.scan_received, self.scan_stamp
        if received is None or stamp is None:
            return False
        age = (self.get_clock().now() - stamp).nanoseconds / 1e9
        return (0.0 <= time.monotonic() - received <= self.P('sensor_timeout')
                and -0.1 <= age <= self.P('sensor_timeout'))

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.P('map_frame'), self.P('base_frame'), Time(),
                                                timeout=Duration(seconds=0.2))
        except TransformException:
            return None
        age = (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds / 1e9
        if not -0.1 <= age <= self.P('sensor_timeout'):
            return None
        tr = t.transform.translation
        return tr.x, tr.y, yaw_of(t.transform.rotation)

    def lidar_mask(self, grid, robot_xy=None):
        """Lidar hits as a boolean grid (live obstacles, e.g. the red cart)."""
        mask = np.zeros(grid.shape, dtype=bool)
        pts = self.obstacles('map')
        if len(pts) and robot_xy is not None:
            d = np.hypot(pts[:, 0] - robot_xy[0], pts[:, 1] - robot_xy[1])
            pts = pts[d < self.P('lidar_plan_range')]
        if len(pts):
            rows = np.floor((pts[:, 1] - grid.oy) / grid.res).astype(int)
            cols = np.floor((pts[:, 0] - grid.ox) / grid.res).astype(int)
            ok = (rows >= 0) & (rows < grid.shape[0]) & (cols >= 0) & (cols < grid.shape[1])
            mask[rows[ok], cols[ok]] = True
        return mask

    def stop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.P('base_frame')
        self.cmd_pub.publish(msg)

    def in_blackout(self, x, y):
        xa, ya = np.array([x]), np.array([y])
        return next((z.name for z in self.zones if z.contains(xa, ya)[0]), None)

    def apply_speed_zones(self, requested_speed, x, y):
        enabled = self.P('speed_zones_enabled')
        limit, names = speed_limit_at(
            x, y, self.P('max_linear_speed'), self.speed_zones if enabled else [])
        status = (enabled, limit, names)
        if status != self.speed_zone_status:
            self.speed_zone_status = status
            self.speed_status_pub.publish(String(data=json.dumps({
                'enabled': enabled, 'zones': list(names), 'max_linear_speed': limit})))
            area = ', '.join(names) if names else 'normal travel'
            if not enabled:
                area = 'speed zones disabled'
            self.get_logger().info(f'Speed limit: {limit:.2f} m/s ({area})')
        # The existing goal approach can request an even slower speed.
        return min(requested_speed, limit)

    # ------------------------------------------------------------- action
    def on_goal(self, goal):
        if goal.pose.header.frame_id != self.P('map_frame'):
            self.get_logger().error('Goal must be expressed in the map frame')
            return GoalResponse.REJECT
        pose = goal.pose.pose.position
        zone = self.in_blackout(pose.x, pose.y)
        if zone:
            self.get_logger().error(f'Rejecting goal ({pose.x:.2f}, {pose.y:.2f}): inside blackout zone "{zone}"')
            return GoalResponse.REJECT
        with self.lock:
            if self.active:
                self.get_logger().warn('Rejecting goal: already navigating (cancel the current one first)')
                return GoalResponse.REJECT
            # Reserve before returning ACCEPT: execution starts asynchronously.
            self.active = True
        return GoalResponse.ACCEPT

    def make_plan(self, start, goal_xy, use_lidar=True):
        """Return (points, message), including live obstacles unless disabled."""
        with self.lock:
            grid, static_cost = self.grid, self.static_cost
        if grid is None:
            return None, 'no map yet'
        sx, sy = start[0], start[1]
        static_pts, static_msg = plan(grid, static_cost, (sx, sy), goal_xy)
        pts, msg = static_pts, static_msg
        if use_lidar:
            live_cost = self.make_cost(grid, extra=self.lidar_mask(grid, (sx, sy)))
            self.publish_costmap(grid, live_cost)   # RViz: what the planner sees right now
            pts, msg = plan(grid, live_cost, (sx, sy), goal_xy)
            if pts is None and static_pts is not None:
                msg = f'live obstacles block the route: {msg}'
        if pts is None and static_pts is None:
            msg = (f'{static_msg}, even on the map alone. The robot thinks it is at '
                   f'({sx:.2f}, {sy:.2f}): if that is wrong, AMCL is mislocalized (fix with '
                   f'2D Pose Estimate in RViz); if it is right, that spot or the goal is '
                   f'cut off on the map (jarvis plan clearpath {sx:.1f} {sy:.1f} '
                   f'{goal_xy[0]:g} {goal_xy[1]:g} shows it)')
        if pts:
            pts = densify(pts, 0.1)
            self.publish_path(pts)
        return pts, msg

    def path_blocked(self, path, idx):
        """True if a live lidar hit sits within robot_radius of the path ahead."""
        pts = self.obstacles('map')
        if not len(pts):
            return False
        ahead, dist = [], 0.0
        for i in range(idx, len(path) - 1):
            ahead.append(path[i])
            dist += math.dist(path[i], path[i + 1])
            if dist > self.P('obstacle_check_ahead'):
                break
        if not ahead:
            return False
        a = np.asarray(ahead)
        d2 = ((pts[:, None, :] - a[None, :, :]) ** 2).sum(axis=2)
        # 0.8 x radius: tolerate small localization error against static walls
        return bool((d2.min(axis=1) < (0.8 * self.P('robot_radius')) ** 2).any())

    def too_close(self, vx, vy):
        """Lidar safety stop: something within stop_distance in the direction of travel."""
        pts = self.obstacles('robot')
        speed = math.hypot(vx, vy)
        if not len(pts) or speed < 1e-3:
            return False
        ux, uy = vx / speed, vy / speed
        near = np.hypot(pts[:, 0], pts[:, 1]) < self.P('stop_distance')
        ahead = (pts[:, 0] * ux + pts[:, 1] * uy) > 0.0
        return bool((near & ahead).any())

    def execute(self, handle):
        self.active = True
        try:
            return self._execute(handle)
        finally:
            self.stop()
            with self.lock:
                self.active = False

    def _execute(self, handle):
        goal = handle.request.pose.pose
        gx, gy, gyaw = goal.position.x, goal.position.y, yaw_of(goal.orientation)
        result = NavigateToPose.Result()
        fb = NavigateToPose.Feedback()
        period = 1.0 / self.P('control_rate')
        started = self.get_clock().now()
        self.get_logger().info(f'Goal: ({gx:.2f}, {gy:.2f}, {math.degrees(gyaw):.0f} deg)')

        def fail(text):
            self.set_state('FAILED', text)
            self.get_logger().error(text)
            handle.abort()
            if hasattr(result, 'error_msg'):
                result.error_msg = text
            return result

        path, idx, last_ok = None, 0, time.time()
        blocked_start = wait_start = None  # BLOCKED bookkeeping (monotonic seconds)
        last_cmd = (0.0, 0.0)  # last commanded direction, robot frame
        self.set_state('MOVING', f'goal ({gx:.2f}, {gy:.2f})')
        unavailable_since = None
        progress_pose, progress_at = None, None
        while rclpy.ok():
            if handle.is_cancel_requested:
                handle.canceled()
                self.set_state('IDLE', 'canceled')
                self.get_logger().info('Goal canceled')
                return result
            pose = self.robot_pose()
            if pose is None or not self.scan_is_fresh():
                self.stop()
                path = None
                progress_pose = None
                if unavailable_since is None:
                    unavailable_since = time.monotonic()
                if time.monotonic() - unavailable_since > self.P('replan_timeout'):
                    return fail('Fresh scan and map->base_link transform unavailable')
                time.sleep(period)
                continue
            unavailable_since = None
            x, y, yaw = pose

            # ---- goal reached?
            d_goal = math.hypot(gx - x, gy - y)
            if d_goal < self.P('xy_goal_tolerance') and abs(wrap(gyaw - yaw)) < self.P('yaw_goal_tolerance'):
                self.stop()
                self.get_logger().info('Goal reached')
                self.set_state('IDLE', 'goal reached')
                handle.succeed()
                return result

            # A valid plan does not establish that controllers are moving the
            # robot. Keep this deadline independent of successful replanning.
            now = time.monotonic()
            if (progress_pose is None
                    or math.hypot(x - progress_pose[0], y - progress_pose[1]) >= self.P('progress_distance')
                    or abs(wrap(yaw - progress_pose[2])) >= self.P('progress_yaw')):
                progress_pose, progress_at = pose, now
            elif now - progress_at > self.P('progress_timeout'):
                return fail('No navigation progress: check controllers, odometry and obstacles')

            # ---- obstacle ahead? Wait first (people and robots usually move
            # away), then replan around it. block_wait differs per robot.
            blocked = path is not None and (self.path_blocked(path, idx) or self.too_close(*last_cmd))
            if blocked:
                self.stop()
                now = time.monotonic()
                if blocked_start is None:
                    blocked_start = wait_start = now
                    self.set_state('BLOCKED', 'obstacle ahead, waiting')
                if now - blocked_start > self.P('blocked_timeout'):
                    return fail('Blocked by an obstacle for too long')
                progress_pose, progress_at = pose, now  # waiting is not "no progress"
                if now - wait_start < self.P('block_wait'):
                    time.sleep(period)
                    continue
                self.get_logger().info('Obstacle did not clear, replanning')
                wait_start = now  # next replan no sooner than block_wait from now
                path = None
                self.set_state('REPLANNING', 'obstacle did not clear')
            elif path is not None and blocked_start is not None:
                blocked_start = wait_start = None
                self.set_state('MOVING', 'path clear')

            # ---- (re)plan when needed
            if path is None:
                self.stop()
                path, msg = self.make_plan(pose, (gx, gy))
                idx = 0
                if path is None:
                    self.stop()
                    if time.time() - last_ok > self.P('replan_timeout'):
                        return fail(f'Planning failed: {msg}')
                    self.get_logger().warn(f'Planning failed ({msg}), retrying', throttle_duration_sec=2.0)
                    time.sleep(1.0)
                    continue
                last_ok = time.time()
                self.get_logger().info(f'Path from ({x:.2f}, {y:.2f}): {path_length(path):.1f} m ({msg})')
                if blocked_start is None:
                    self.set_state('MOVING', 'following path')

            # ---- follow: closest point, then lookahead point
            window = path[idx:idx + 40]
            idx += min(range(len(window)), key=lambda i: math.hypot(window[i][0] - x, window[i][1] - y))
            look, acc = path[-1], 0.0
            for i in range(idx, len(path) - 1):
                acc += math.dist(path[i], path[i + 1])
                if acc >= self.P('lookahead'):
                    look = path[i + 1]
                    break
            dx, dy = look[0] - x, look[1] - y
            dist = math.hypot(dx, dy)
            speed = min(self.P('max_linear_speed'), 0.8 * d_goal)
            speed = self.apply_speed_zones(speed, x, y)
            if d_goal < self.P('xy_goal_tolerance'):
                speed = 0.0
            vmx, vmy = (dx / dist * speed, dy / dist * speed) if dist > 1e-6 else (0.0, 0.0)
            vx = math.cos(yaw) * vmx + math.sin(yaw) * vmy        # map -> robot frame
            vy = -math.sin(yaw) * vmx + math.cos(yaw) * vmy
            # Face the direction of travel (lidar is on the front) until close,
            # then turn to the requested goal heading.
            heading = gyaw if d_goal < 1.0 or dist < 1e-6 else math.atan2(dy, dx)
            err = wrap(heading - yaw)
            wz = clamp(1.5 * err, self.P('max_angular_speed'))
            if not self.P('holonomic'):
                vy = 0.0
                vx = math.hypot(vmx, vmy) if abs(err) < 0.6 else 0.0
            last_cmd = (vx, vy)  # intended direction; next cycle treats too-close as BLOCKED
            if self.too_close(vx, vy):
                vx = vy = wz = 0.0
                self.get_logger().warn('Too close to an obstacle, stopping', throttle_duration_sec=2.0)

            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = self.P('base_frame')
            cmd.twist.linear.x, cmd.twist.linear.y, cmd.twist.angular.z = vx, vy, wz
            self.cmd_pub.publish(cmd)

            fb.current_pose.header.frame_id = self.P('map_frame')
            fb.current_pose.pose.position.x, fb.current_pose.pose.position.y = x, y
            fb.distance_remaining = float(path_length([(x, y)] + path[idx:])) if path else float(d_goal)
            fb.navigation_time = (self.get_clock().now() - started).to_msg()
            handle.publish_feedback(fb)
            time.sleep(period)
        return result

    # ------------------------------------------------------------- outputs
    def publish_path(self, pts):
        msg = Path()
        msg.header.frame_id = self.P('map_frame')
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def publish_zones(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for i, z in enumerate(self.zones):
            outline = Marker()
            outline.header.frame_id = self.P('map_frame')
            outline.header.stamp = stamp
            outline.ns, outline.id = 'blackout_outline', i
            outline.type, outline.action = Marker.LINE_STRIP, Marker.ADD
            outline.scale.x = 0.08
            outline.color.r, outline.color.a = 1.0, 1.0
            outline.pose.orientation.w = 1.0
            outline.points = [Point(x=float(px), y=float(py), z=0.05) for px, py in z.outline()]
            label = Marker()
            label.header = outline.header
            label.ns, label.id = 'blackout_label', i
            label.type, label.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            cx = sum(p.x for p in outline.points[:-1]) / max(1, len(outline.points) - 1)
            cy = sum(p.y for p in outline.points[:-1]) / max(1, len(outline.points) - 1)
            label.pose.position.x, label.pose.position.y, label.pose.position.z = cx, cy, 0.5
            label.pose.orientation.w = 1.0
            label.scale.z = 0.35
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f'BLACKOUT: {z.name}'
            arr.markers += [outline, label]
        self.zone_pub.publish(arr)
        self.publish_speed_zones(stamp)

    def publish_speed_zones(self, stamp):
        arr = MarkerArray()
        # Clear old markers when zones are switched off for comparison runs.
        arr.markers.append(Marker(action=Marker.DELETEALL))
        if self.P('speed_zones_enabled'):
            for i, zone in enumerate(self.speed_zones):
                outline = Marker()
                outline.header.frame_id, outline.header.stamp = self.P('map_frame'), stamp
                outline.ns, outline.id = 'speed_zone_outline', i
                outline.type, outline.action = Marker.LINE_STRIP, Marker.ADD
                outline.pose.orientation.w = 1.0
                outline.scale.x = 0.08
                outline.color.r, outline.color.g, outline.color.a = 1.0, 0.65, 1.0
                outline.points = [Point(x=x, y=y, z=0.07) for x, y in zone.outline()]
                label = Marker()
                label.header = outline.header
                label.ns, label.id = 'speed_zone_label', i
                label.type, label.action = Marker.TEXT_VIEW_FACING, Marker.ADD
                label.pose.position.x, label.pose.position.y = zone.center
                label.pose.position.z, label.pose.orientation.w = 0.6, 1.0
                label.scale.z = 0.35
                label.color.r, label.color.g, label.color.a = 1.0, 0.65, 1.0
                label.text = f'{zone.name}: {zone.max_speed:.2f} m/s'
                arr.markers.extend([outline, label])
        self.speed_marker_pub.publish(arr)

    def publish_costmap(self, grid, cost):
        msg = OccupancyGrid()
        msg.header.frame_id = self.P('map_frame')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = grid.res
        msg.info.height, msg.info.width = grid.shape
        msg.info.origin.position.x, msg.info.origin.position.y = grid.ox, grid.oy
        msg.info.origin.orientation.w = 1.0
        vals = np.where(np.isfinite(cost), np.clip((cost - 1.0) * 15.0, 0, 90), 100).astype(np.int8)
        msg.data = vals.ravel().tolist()
        self.cost_pub.publish(msg)

    def publish_initial_pose(self):
        if self.init_pub.get_subscription_count() == 0:
            return
        x, y, yaw = self.P('initial_pose')
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.P('map_frame')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.07
        self.init_pub.publish(msg)
        self.get_logger().info(f'Published initial pose ({x}, {y}, {yaw}) for AMCL')
        self.init_timer.cancel()


def main():
    rclpy.init()
    node = Pathfinder()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
