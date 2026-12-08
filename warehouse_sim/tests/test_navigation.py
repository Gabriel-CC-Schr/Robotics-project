"""Behavioral regression tests; source ROS Jazzy first. No ROS graph or Gazebo.

Only the project's generated Deliver interface is substituted: the tests exercise
real node methods and ROS message classes using fake publishers/action handles.
"""
import asyncio
import importlib.util
import sys
import threading
import types
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import AsyncMock, Mock, call, patch

import numpy as np
from geometry_msgs.msg import PoseStamped, TransformStamped
from sensor_msgs.msg import LaserScan
from rclpy.action import CancelResponse, GoalResponse
from rclpy.time import Time
from rclpy.clock_type import ClockType

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/pathfinding'))
from warehouse_pathfinding import pathfinder_node as pf
from warehouse_pathfinding.map_io import load_map_yaml
from warehouse_pathfinding.planner import GridMap, build_cost_grid, downsample_occupancy, plan
from warehouse_pathfinding.zones import load_zones

# Mission code needs a colcon-generated interface that is not installed on host.
interface = types.ModuleType('warehouse_interfaces.action')
interface.Deliver = NS(Feedback=lambda **kw: NS(**kw), Result=lambda **kw: NS(**kw))
spec = importlib.util.spec_from_file_location('mission_under_test',
    ROOT / 'src/mission/warehouse_mission/mission_manager.py')
mission = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, {'warehouse_interfaces.action': interface}):
    spec.loader.exec_module(mission)


def pathfinder():
    node = object.__new__(pf.Pathfinder)
    params = dict(map_frame='map', base_frame='base_link', sensor_timeout=1.0,
                  robot_radius=0.45, safety_margin=0.6, unknown_is_free=False,
                  lidar_plan_range=4.0, replan_timeout=0.1, control_rate=10.0,
                  self_filter=[0.45, 0.4], progress_timeout=30.0,
                  progress_distance=0.1, progress_yaw=0.15,
                  xy_goal_tolerance=0.15, yaw_goal_tolerance=0.15,
                  lookahead=0.6, max_linear_speed=0.5, max_angular_speed=1.0,
                  holonomic=True, block_wait=2.0, blocked_timeout=60.0,
                  speed_zones_enabled=True)
    node.P = params.__getitem__
    node.lock = threading.Lock()
    node.active = False
    node.scan_received = node.scan_stamp = None
    node.scan_xy = node.scan_robot = np.zeros((0, 2))
    node.cloud_xy = node.cloud_robot = np.zeros((0, 2))
    node.cloud_received = None
    node.state = node.state_reason = None
    node.state_pub = Mock()
    node.speed_zones = []
    node.speed_zone_status = None
    node.speed_status_pub = Mock()
    node.get_logger = Mock(return_value=Mock())
    node.get_clock = Mock(return_value=NS(now=lambda: Time(seconds=10, clock_type=ClockType.ROS_TIME)))
    node.publish_costmap = Mock()
    node.publish_path = Mock()
    node.stop = Mock()
    return node


class NavigationTests(unittest.TestCase):
    def test_blocked_goal_is_rejected_instead_of_silently_moved(self):
        grid = GridMap(np.zeros((40, 40), dtype=np.int8), 0.1, 0, 0)
        cost = np.ones((40, 40))
        cost[14:18, 14:18] = np.inf
        points, message = plan(grid, cost, (0.5, 0.5), (1.55, 1.55))
        self.assertIsNone(points)
        self.assertIn('goal is inside', message)

    def test_stationary_robot_aborts_even_with_valid_plan(self):
        node = pathfinder()
        node.robot_pose = Mock(return_value=(0, 0, 0))
        node.scan_is_fresh = Mock(return_value=True)
        node.make_plan = Mock(return_value=([(0, 0), (2, 0)], 'ok'))
        node.path_blocked = Mock(return_value=False)
        node.too_close = Mock(return_value=False)
        node.cmd_pub = Mock()
        goal = PoseStamped()
        goal.pose.position.x = 2.0
        goal.pose.orientation.w = 1.0
        handle = NS(request=NS(pose=goal), is_cancel_requested=False,
                    abort=Mock(), succeed=Mock(), publish_feedback=Mock())
        events = Mock()
        events.attach_mock(handle.abort, 'abort')
        events.attach_mock(node.stop, 'stop')
        with patch.object(pf.rclpy, 'ok', return_value=True), \
             patch.object(pf.time, 'sleep'), \
             patch.object(pf.time, 'monotonic', side_effect=[0.0, 31.0]):
            result = node.execute(handle)
        handle.abort.assert_called_once()
        handle.succeed.assert_not_called()
        self.assertIn('No navigation progress', result.error_msg)
        # Planning may also stop first; the abort must be followed by a stop.
        self.assertEqual(events.mock_calls[-2:], [call.abort(), call.stop()])
        self.assertFalse(node.active)

    def test_translation_or_rotation_keeps_progress_deadline_alive(self):
        for intermediate in ([(0.11, 0, 0), (0.22, 0, 0)],
                             [(0, 0, 0.2), (0, 0, 0.4)]):
            with self.subTest(poses=intermediate):
                node = pathfinder()
                node.robot_pose = Mock(side_effect=[(0, 0, 0), *intermediate, (2, 0, 0)])
                node.scan_is_fresh = Mock(return_value=True)
                node.make_plan = Mock(return_value=([(0, 0), (2, 0)], 'ok'))
                node.path_blocked = Mock(return_value=False)
                node.too_close = Mock(return_value=False)
                node.cmd_pub = Mock()
                goal = PoseStamped()
                goal.pose.position.x = 2.0
                goal.pose.orientation.w = 1.0
                handle = NS(request=NS(pose=goal), is_cancel_requested=False,
                            abort=Mock(), succeed=Mock(), publish_feedback=Mock())
                with patch.object(pf.rclpy, 'ok', return_value=True), \
                     patch.object(pf.time, 'sleep'), \
                     patch.object(pf.time, 'monotonic', side_effect=[0.0, 20.0, 40.0]):
                    node.execute(handle)
                handle.succeed.assert_called_once()
                handle.abort.assert_not_called()

    def test_scans_use_acquisition_time_and_invalid_scans_do_not_refresh_health(self):
        node = pathfinder()
        node.tf_buffer = Mock()
        transform = TransformStamped()
        transform.transform.rotation.w = 1.0
        node.tf_buffer.lookup_transform.return_value = transform
        scan = LaserScan()
        scan.header.stamp = Time(seconds=9.5).to_msg()
        scan.header.frame_id = 'base_link'
        scan.range_min, scan.range_max = 0.05, 25.0
        scan.ranges = [float('nan'), -1.0]
        node.on_scan(scan)
        self.assertIsNone(node.scan_received)
        node.tf_buffer.lookup_transform.assert_not_called()
        scan.ranges = [float('inf')]
        with patch.object(pf.time, 'monotonic', return_value=20):
            node.on_scan(scan)
            self.assertTrue(node.scan_is_fresh())
        self.assertEqual(node.scan_robot.shape, (0, 2))
        for call in node.tf_buffer.lookup_transform.call_args_list:
            self.assertEqual(call.args[2].nanoseconds, 9_500_000_000)

    def test_scan_watchdog_checks_receipt_and_message_age(self):
        node = pathfinder()
        self.assertFalse(node.scan_is_fresh())
        with patch.object(pf.time, 'monotonic', return_value=20):
            node.scan_received, node.scan_stamp = 19.5, Time(seconds=9.5, clock_type=ClockType.ROS_TIME)
            self.assertTrue(node.scan_is_fresh())
            node.scan_received = 18
            self.assertFalse(node.scan_is_fresh())
            node.scan_received, node.scan_stamp = 19.5, Time(seconds=8, clock_type=ClockType.ROS_TIME)
            self.assertFalse(node.scan_is_fresh())
            node.scan_stamp = Time(seconds=11, clock_type=ClockType.ROS_TIME)
            self.assertFalse(node.scan_is_fresh())

    def test_goal_reserves_robot_and_rejects_wrong_frame(self):
        node = pathfinder()
        node.in_blackout = Mock(return_value=None)
        goal = NS(pose=PoseStamped())
        goal.pose.header.frame_id = 'odom'
        self.assertEqual(node.on_goal(goal), GoalResponse.REJECT)
        goal.pose.header.frame_id = 'map'
        self.assertEqual(node.on_goal(goal), GoalResponse.ACCEPT)
        self.assertEqual(node.on_goal(goal), GoalResponse.REJECT)

    def test_live_obstacles_cannot_fall_back_to_static_route(self):
        node = pathfinder()
        node.grid = GridMap(np.zeros((30, 30), dtype=np.int8), 0.1, 0, 0)
        node.zones = []
        node.static_cost = build_cost_grid(node.grid, robot_radius=0)
        # A complete wall divides the map, while the static map is all free.
        node.scan_xy = np.array([(1.5, y / 10) for y in range(30)])
        pts, msg = node.make_plan((0.5, 1.5), (2.5, 1.5))
        self.assertIsNone(pts)
        self.assertIn('live obstacles', msg)

    def test_missing_scan_stops_and_eventually_aborts(self):
        node = pathfinder()
        node.robot_pose = Mock(return_value=(0, 0, 0))
        node.scan_is_fresh = Mock(return_value=False)
        node.cmd_pub = Mock()
        node.make_plan = Mock()
        goal = PoseStamped()
        goal.pose.position.x = 2.0
        handle = NS(request=NS(pose=goal), is_cancel_requested=False, abort=Mock())
        with patch.object(pf.rclpy, 'ok', return_value=True), \
             patch.object(pf.time, 'sleep'), \
             patch.object(pf.time, 'monotonic', side_effect=[1.0, 1.0, 1.2]):
            node._execute(handle)
        handle.abort.assert_called_once()
        node.stop.assert_called()
        node.make_plan.assert_not_called()
        node.cmd_pub.publish.assert_not_called()

    def test_stale_tf_is_not_used_as_current_pose(self):
        node = pathfinder()
        node.tf_buffer = Mock()
        node.tf_buffer.lookup_transform.return_value = NS(
            header=NS(stamp=Time(seconds=8).to_msg()))
        self.assertIsNone(node.robot_pose())

    def test_namespaced_rviz_subscription(self):
        # Exercise construction up to ActionServer creation without a ROS graph.
        subscriptions = []
        def subscribe(_self, _type, topic, *_args, **_kw):
            subscriptions.append(topic)
        values = {}
        with patch.object(pf.Node, '__init__', return_value=None), \
             patch.object(pf.Node, 'declare_parameter', side_effect=lambda n, v: values.setdefault(n, v)), \
             patch.object(pf.Node, 'get_parameter', side_effect=lambda n: NS(value=values[n])), \
             patch.object(pf.Node, 'get_logger', return_value=Mock()), \
             patch.object(pf.Node, 'create_subscription', subscribe), \
             patch.object(pf.Node, 'create_publisher', return_value=Mock()), \
             patch.object(pf.Node, 'create_timer'), \
             patch.object(pf, 'Buffer'), patch.object(pf, 'TransformListener'), \
             patch.object(pf, 'ActionServer'), patch.object(pf, 'ActionClient'):
            pf.Pathfinder()
        self.assertIn('goal_pose', subscriptions)
        self.assertNotIn('/goal_pose', subscriptions)

    def test_saved_map_has_routes_from_both_spawns_to_every_station(self):
        import yaml
        fine = load_map_yaml(ROOT / 'maps/warehouse_map_clean.yaml')
        grid = GridMap(downsample_occupancy(fine.data, 2), 2 * fine.res, fine.ox, fine.oy)
        zones = load_zones(ROOT / 'src/pathfinding/config/blackout_zones.yaml', 'clearpath')
        cost = build_cost_grid(grid, zones)
        stations = yaml.safe_load((ROOT / 'src/mission/config/stations_clearpath.yaml').read_text())['/**']['ros__parameters']
        for start in ((0, 0), (2, 0)):
            for i, name in enumerate(stations['station_names']):
                with self.subTest(start=start, station=name):
                    goal = stations['station_poses'][3*i:3*i+2]
                    points, message = plan(grid, cost, start, goal)
                    self.assertIsNotNone(points, message)
                    self.assertEqual(tuple(points[-1]), tuple(goal), 'goal was snapped')

    def test_checkpoint_short_routes_have_free_starts_and_exact_goals(self):
        import yaml
        fine = load_map_yaml(ROOT / 'maps/warehouse_map_clean.yaml')
        params = yaml.safe_load((ROOT / 'src/pathfinding/config/pathfinder.yaml').read_text())['/**']['ros__parameters']
        factor = round(params['plan_resolution'] / fine.res)
        grid = GridMap(downsample_occupancy(fine.data, factor), factor * fine.res, fine.ox, fine.oy)
        cost = build_cost_grid(grid,
                              load_zones(ROOT / 'src/pathfinding/config/blackout_zones.yaml', 'clearpath'),
                              robot_radius=params['robot_radius'], safety_margin=params['safety_margin'],
                              unknown_is_free=params['unknown_is_free'])
        for start, goal in (((0, 0), (0, 2)), ((2, 0), (2, 2)),
                            ((0, 2), (0, 4)), ((2, 2), (2, 4))):
            with self.subTest(start=start, goal=goal):
                self.assertTrue(np.isfinite(cost[grid.world_to_cell(*start)]), 'start must not need snapping')
                points, message = plan(grid, cost, start, goal)
                self.assertIsNotNone(points, message)
                self.assertEqual(tuple(points[-1]), goal)


class MissionTests(unittest.IsolatedAsyncioTestCase):
    def manager(self):
        node = object.__new__(mission.MissionManager)
        node._goal_lock = threading.Lock()
        node._nav_handle = None
        node._cancel_requested = False
        node.busy = False
        node.stations = {'pickup': (0, 0, 0), 'dropoff': (2, 0, 0)}
        node._status = Mock()
        node._pose = Mock(return_value=PoseStamped())
        node.get_logger = Mock(return_value=Mock())
        return node

    async def test_delivery_reservation_prevents_double_acceptance(self):
        node = self.manager()
        goal = NS(pickup='pickup', dropoff='dropoff')
        self.assertEqual(node._on_goal(goal), GoalResponse.ACCEPT)
        self.assertEqual(node._on_goal(goal), GoalResponse.REJECT)

    async def test_cancellation_during_navigation_waits_for_child_then_releases(self):
        node = self.manager()
        result = asyncio.get_running_loop().create_future()
        child = NS(accepted=True, cancel_goal_async=Mock(), get_result_async=lambda: result)
        node.nav = NS(wait_for_server=Mock(return_value=True),
                      send_goal_async=AsyncMock(return_value=child))
        handle = NS(request=NS(pickup='pickup', dropoff='dropoff'),
                    is_cancel_requested=False, canceled=Mock(), abort=Mock(),
                    succeed=Mock(), publish_feedback=Mock())
        task = asyncio.create_task(node._execute(handle))
        await asyncio.sleep(0)
        self.assertTrue(node.busy)
        self.assertEqual(node._on_cancel(handle), CancelResponse.ACCEPT)
        child.cancel_goal_async.assert_called_once()
        handle.is_cancel_requested = True
        self.assertFalse(task.done())
        result.set_result(NS(status=5))
        answer = await task
        self.assertFalse(answer.success)
        handle.canceled.assert_called_once()
        handle.succeed.assert_not_called()
        self.assertEqual(node.nav.send_goal_async.await_count, 1)
        self.assertFalse(node.busy)

    async def test_cancellation_before_child_acceptance_is_forwarded(self):
        node = self.manager()
        child = NS(accepted=True, cancel_goal_async=Mock(),
                   get_result_async=AsyncMock(return_value=NS(status=5)))
        node.nav = NS(send_goal_async=AsyncMock(return_value=child))
        handle = NS(is_cancel_requested=True, publish_feedback=Mock())
        await node._go_to('pickup', 'to_pickup', handle)
        child.cancel_goal_async.assert_called_once()
        self.assertIsNone(node._nav_handle)

    async def test_cancel_callback_before_child_response_is_not_lost(self):
        node = self.manager()
        child = NS(accepted=True, cancel_goal_async=Mock(),
                   get_result_async=AsyncMock(return_value=NS(status=5)))
        handle = NS(is_cancel_requested=False, publish_feedback=Mock())
        async def accept(*args, **kwargs):
            node._on_cancel(handle)
            return child
        node.nav = NS(send_goal_async=accept)
        await node._go_to('pickup', 'to_pickup', handle)
        child.cancel_goal_async.assert_called_once()

    async def test_successful_delivery_runs_pickup_then_dropoff(self):
        node = self.manager()
        node.nav = NS(wait_for_server=Mock(return_value=True))
        node._go_to = AsyncMock(return_value=(True, ''))
        handle = NS(request=NS(pickup='pickup', dropoff='dropoff'),
                    is_cancel_requested=False, canceled=Mock(), abort=Mock(),
                    succeed=Mock(), publish_feedback=Mock())
        result = await node._execute(handle)
        self.assertTrue(result.success)
        self.assertEqual([call.args[:2] for call in node._go_to.await_args_list],
                         [('pickup', 'to_pickup'), ('dropoff', 'to_dropoff')])
        handle.succeed.assert_called_once()
        self.assertFalse(node.busy)


if __name__ == '__main__':
    unittest.main()
