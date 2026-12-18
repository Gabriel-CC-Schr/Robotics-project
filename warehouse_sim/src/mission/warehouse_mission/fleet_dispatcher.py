"""Checkpoint dispatcher: nearest available robot drives to an item location.

Requests: /fleet/tasks std_msgs/String JSON {item, x, y, yaw?} in map coordinates.
Results: /fleet/status JSON snapshots. Arrival never means physical pickup.
All callbacks run on one executor thread; reservation precedes the async send.
"""
from dataclasses import dataclass
import json
import math
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
import numpy as np
from nav_msgs.msg import OccupancyGrid
from warehouse_pathfinding.planner import (GridMap, build_cost_grid, downsample_occupancy,
                                           path_length, plan)
from warehouse_pathfinding.zones import load_zones
from tf2_ros import Buffer, TransformException, TransformListener


def parse_task(text):
    request = json.loads(text)
    if not isinstance(request, dict):
        raise ValueError('Expected a JSON object with item, x, y, optional yaw')
    item = request.get('item')
    if not isinstance(item, str) or not item.strip() or len(item) > 100:
        raise ValueError('item must be a nonempty unique ID of at most 100 characters')
    values = []
    for key in ('x', 'y', 'yaw'):
        value = request.get(key, 0.0) if key == 'yaw' else request.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{key} must be a finite number')
        values.append(float(value))
    return item, values


@dataclass
class Robot:
    client: object
    tf: object
    tf_node: object = None
    listener: object = None
    item: str = None
    external_busy: bool = False
    quarantine: str = ''


@dataclass
class Task:
    item: str
    pose: list
    robot: str = None
    state: str = 'pending'
    reason: str = ''
    started: float = 0.0
    handle: object = None
    timed_out: bool = False


class FleetDispatcher(Node):
    def __init__(self):
        super().__init__('fleet_dispatcher')
        self.declare_parameter('robots', ['r100_0000', 'r100_0001'])
        self.pose_timeout = self.declare_parameter('pose_timeout', 1.0).value
        self.accept_timeout = self.declare_parameter('accept_timeout', 30.0).value
        self.task_timeout = self.declare_parameter('task_timeout', 600.0).value
        # Opt-in demo mode. Default reproduces Santosh's working dispatcher.
        self.selection_mode = self.declare_parameter('selection_mode', 'distance').value
        if self.selection_mode not in ('distance', 'astar'):
            raise ValueError('selection_mode must be distance or astar')
        self.zones_file = self.declare_parameter('zones_file', '').value
        self.zone_world = self.declare_parameter('zone_world', 'clearpath').value
        self.route_grid = None
        self.route_cost = None
        self.route_zones = []
        if self.selection_mode == 'astar':
            self.route_zones = load_zones(self.zones_file, self.zone_world)
        names = self.get_parameter('robots').value
        if len(set(names)) != len(names) or not names or any('/' in n or not n for n in names):
            raise ValueError('robots must be distinct simple namespace names')
        self.robots = {}
        self.tasks = {}
        self.last_event = {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, '/fleet/status', latched)
        for name in names:
            # Separate listeners preserve the existing TF topic isolation. Frame
            # IDs can remain map/odom/base_link in each independent buffer.
            node = Node('dispatcher_tf', namespace=name, cli_args=[
                '--ros-args', '-r', f'/tf:=/{name}/tf',
                '-r', f'/tf_static:=/{name}/tf_static'],
                parameter_overrides=[Parameter('use_sim_time', value=True)])
            buffer = Buffer()
            self.robots[name] = Robot(
                ActionClient(self, NavigateToPose, f'/{name}/navigate_to_pose'),
                buffer, node, TransformListener(buffer, node))
            self.create_subscription(GoalStatusArray, f'/{name}/navigate_to_pose/_action/status',
                                     lambda msg, name=name: self.on_robot_status(name, msg), latched)
        if self.selection_mode == 'astar':
            # Same latched map used by Robot 1's pathfinder. Both use same map.
            self.create_subscription(OccupancyGrid, f'/{names[0]}/map',
                                     self.on_map, latched)
        self.create_subscription(String, '/fleet/tasks', self.on_task, 10)
        self.create_timer(1.0, self.tick)
        self.emit('ready', reason=f'Assignment mode: {self.selection_mode}; zones={len(self.route_zones)}')

    def on_map(self, message):
        """Cache the same static inflated cost grid used by pathfinder_node."""
        info = message.info
        fine = np.asarray(message.data, dtype=np.int8).reshape(info.height, info.width)
        factor = max(1, int(round(0.10 / info.resolution)))
        grid = GridMap(downsample_occupancy(fine, factor),
                       info.resolution * factor,
                       info.origin.position.x, info.origin.position.y)
        cost = build_cost_grid(grid, self.route_zones,
                               robot_radius=0.45, safety_margin=0.60,
                               unknown_is_free=False)
        self.route_grid, self.route_cost = grid, cost
        self.get_logger().info(f'A* dispatcher map ready: {grid.shape}, '
                               f'zones={len(self.route_zones)}')

    def select_robot(self, poses, goal_xy):
        """Return (name, selection_reason); fail closed if no valid A* route."""
        if self.selection_mode == 'distance':
            name = min(poses, key=lambda n: (math.dist(poses[n], goal_xy), n))
            return name, f'{name}; straight-line distance, not shortest planned path'
        if self.route_grid is None:
            raise ValueError('A* dispatcher map not received; retry after map ready')
        routes = {}
        for name, start_xy in poses.items():
            points, explanation = plan(self.route_grid, self.route_cost,
                                       start_xy, goal_xy)
            if points is not None:
                routes[name] = path_length(points)
            else:
                self.get_logger().warn(f'No static A* route for {name}: {explanation}')
        if not routes:
            raise ValueError('No available robot has a static A* route to goal')
        name = min(routes, key=lambda n: (routes[n], n))
        metrics = ', '.join(f'{n}={d:.2f}m' for n, d in sorted(routes.items()))
        return name, f'{name}; shortest A* route ({metrics}); zones={len(self.route_zones)}'

    def available_poses(self):
        poses = {}
        for name, robot in self.robots.items():
            if robot.item or robot.external_busy or robot.quarantine or not robot.client.server_is_ready():
                continue
            try:
                transform = robot.tf.lookup_transform('map', 'base_link', Time())
            except TransformException:
                continue
            age = (self.get_clock().now() - Time.from_msg(transform.header.stamp)).nanoseconds / 1e9
            xy = (transform.transform.translation.x, transform.transform.translation.y)
            if -0.1 <= age <= self.pose_timeout and all(math.isfinite(v) for v in xy):
                poses[name] = xy
        return poses

    def on_robot_status(self, name, message):
        self.robots[name].external_busy = any(
            entry.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                             GoalStatus.STATUS_CANCELING) for entry in message.status_list)

    def emit(self, event, item=None, reason=''):
        self.last_event = {'event': event, 'item': item, 'reason': reason}
        self.get_logger().info(json.dumps(self.last_event))
        self.publish_status()

    def publish_status(self):
        poses = self.available_poses()
        snapshot = dict(self.last_event)
        snapshot['robots'] = {
            name: {'state': ('uncertain' if r.quarantine else 'busy' if r.item or r.external_busy
                             else 'available' if name in poses else 'unavailable'),
                   'item': r.item, 'reason': r.quarantine}
            for name, r in self.robots.items()}
        snapshot['tasks'] = {
            item: {'robot': t.robot, 'state': t.state, 'reason': t.reason}
            for item, t in self.tasks.items()}
        self.status.publish(String(data=json.dumps(snapshot)))

    def on_task(self, message):
        try:
            item, pose = parse_task(message.data)
        except (ValueError, TypeError, OverflowError) as error:
            self.emit('invalid_request', reason=str(error))
            return
        if item in self.tasks:
            self.emit('duplicate_ignored', item, 'Use a new item ID to retry a terminal task')
            return
        task = Task(item, pose, started=time.monotonic())
        self.tasks[item] = task
        poses = self.available_poses()
        if not poses:
            task.state, task.reason = 'rejected', 'No available robot with fresh map TF and action server'
            self.emit('rejected', item, task.reason)
            return
        try:
            name, assignment_reason = self.select_robot(poses, pose[:2])
        except ValueError as error:
            task.state, task.reason = 'rejected', str(error)
            self.emit('rejected', item, task.reason)
            return
        robot = self.robots[name]
        robot.item = item  # Reserve before sending; callbacks cannot double assign.
        task.robot = name
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = self.get_clock().now().to_msg()
        goal_pose.pose.position.x, goal_pose.pose.position.y = pose[:2]
        goal_pose.pose.orientation.z = math.sin(pose[2] / 2)
        goal_pose.pose.orientation.w = math.cos(pose[2] / 2)
        self.emit('assigned', item, assignment_reason)
        try:
            future = robot.client.send_goal_async(NavigateToPose.Goal(pose=goal_pose))
            future.add_done_callback(lambda future: self.on_response(task, future))
        except Exception as error:
            self.uncertain(task, f'Goal send failed; remote state unconfirmed: {error}')

    def uncertain(self, task, reason):
        task.state, task.reason = 'uncertain', reason
        self.robots[task.robot].quarantine = reason
        self.emit('uncertain', task.item, reason)

    def on_response(self, task, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.finish(task, 'rejected', 'Navigation server rejected the goal')
                return
            task.handle = handle
            task.state = 'cancel_requested' if task.timed_out else 'navigating'
            self.emit('cancel_requested' if task.timed_out else 'accepted', task.item)
            handle.get_result_async().add_done_callback(lambda future: self.on_result(task, future))
            if task.timed_out and self.robots[task.robot].item == task.item:
                handle.cancel_goal_async()
        except Exception as error:
            self.uncertain(task, f'Navigation response lost; retaining reservation: {error}')

    def on_result(self, task, future):
        try:
            result = future.result()
            if result.status == GoalStatus.STATUS_SUCCEEDED and getattr(result.result, 'error_code', 0) == 0:
                self.finish(task, 'succeeded', 'Arrived at item location; no physical pickup performed')
            elif result.status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED,
                                   GoalStatus.STATUS_SUCCEEDED):
                state = 'canceled' if result.status == GoalStatus.STATUS_CANCELED else 'failed'
                self.finish(task, state, getattr(result.result, 'error_msg', '') or
                            f'Navigation ended with status {result.status}')
            else:
                self.uncertain(task, f'Unexpected nonterminal navigation status {result.status}')
        except Exception as error:
            self.uncertain(task, f'Navigation result lost; retaining reservation: {error}')

    def finish(self, task, state, reason):
        robot = self.robots[task.robot]
        robot.item, robot.quarantine = None, ''
        task.state, task.reason = state, reason
        self.emit(state, task.item, reason)

    def tick(self):
        now = time.monotonic()
        for task in self.tasks.values():
            if task.robot is None or self.robots[task.robot].item != task.item or task.timed_out:
                continue
            limit = self.accept_timeout if task.handle is None else self.task_timeout
            if now - task.started > limit:
                task.timed_out = True
                self.uncertain(task, 'Timed out; reservation held until terminal result or simulation restart')
                if task.handle is not None:
                    try:
                        task.handle.cancel_goal_async()
                    except Exception as error:
                        self.get_logger().error(f'Cancellation unconfirmed: {error}')
        self.publish_status()


def main():
    rclpy.init()
    node = FleetDispatcher()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    for robot in node.robots.values():
        executor.add_node(robot.tf_node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        for robot in node.robots.values():
            robot.tf_node.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
