"""Speed-limit boundaries/configuration plus real follower behavior with fake ROS I/O.

Pure tests run without ROS. Source ROS Jazzy to also run the follower tests.
"""
import importlib.util
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/pathfinding'))
from warehouse_pathfinding.speed_zones import SpeedZone, load_speed_zones, speed_limit_at


class SpeedZoneTests(unittest.TestCase):
    def setUp(self):
        self.zone = SpeedZone('pickup_A_approach', (-5, -13), (2, 4), 0.3)

    def load(self, entries):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'zones.yaml'
            path.write_text(yaml.safe_dump(entries))
            return load_speed_zones(path, 'clearpath')

    def test_entry_and_exit_restore_the_normal_limit(self):
        self.assertEqual(speed_limit_at(-5, -9, 0.5, [self.zone]), (0.5, ()))
        self.assertEqual(speed_limit_at(-5, -13, 0.5, [self.zone]), (0.3, (self.zone.name,)))
        self.assertEqual(speed_limit_at(-5, -17, 0.5, [self.zone]), (0.5, ()))

    def test_all_edges_and_corners_are_included(self):
        for point in [(-6, -15), (-4, -11), (-5, -15), (-5, -11), (-6, -13), (-4, -13)]:
            with self.subTest(point=point):
                self.assertEqual(speed_limit_at(*point, 0.5, [self.zone])[0], 0.3)
        for point in [(-6.001, -13), (-3.999, -13), (-5, -15.001), (-5, -10.999)]:
            with self.subTest(point=point):
                self.assertEqual(speed_limit_at(*point, 0.5, [self.zone])[0], 0.5)

    def test_overlapping_zones_use_the_lowest_limit(self):
        slower = SpeedZone('extra_caution', (-5, -13), (1, 1), 0.1)
        self.assertEqual(speed_limit_at(-5, -13, 0.5, [self.zone, slower]),
                         (0.1, (self.zone.name, slower.name)))

    def test_a_zone_never_increases_a_lower_normal_limit(self):
        self.assertEqual(speed_limit_at(-5, -13, 0.1, [self.zone])[0], 0.1)

    def test_disabled_entries_and_missing_world_have_no_limit(self):
        self.assertEqual(self.load({'clearpath': [{'name': 'off', 'enabled': False}]}), [])
        self.assertEqual(self.load({'ours': []}), [])
        self.assertEqual(load_speed_zones('', 'clearpath'), [])

    def test_invalid_geometry_and_limits_fail_instead_of_silently_disabling(self):
        good = dict(name='test', center=[0, 0], size=[2, 2], max_speed=0.2)
        for change in [dict(max_speed=0), dict(max_speed=-0.2), dict(max_speed=float('nan')),
                       dict(max_speed=float('inf')), dict(max_speed=True),
                       dict(size=[-2, 2]), dict(size=[0, 2]), dict(size=[2]),
                       dict(center=[0, float('inf')]), dict(center=[0]), dict(name=''),
                       dict(type='circle'), dict(enabled='false')]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.load({'clearpath': [dict(good, **change)]})
        for entries in [[good, good], [dict(name='incomplete')], ['not a zone']]:
            with self.subTest(entries=entries), self.assertRaises(ValueError):
                self.load({'clearpath': entries})

    def test_unknown_or_nonfinite_position_cannot_return_a_normal_speed(self):
        for point in [(float('nan'), 0), (0, float('inf'))]:
            with self.subTest(point=point), self.assertRaises(ValueError):
                speed_limit_at(*point, 0.5, [self.zone])

    def test_malformed_document_cannot_silently_disable_the_feature(self):
        for document in [False, [], 'clearpath', 2, {'clearpath': {}}]:
            with self.subTest(document=document), self.assertRaises(ValueError):
                self.load(document)

    def test_pickup_zone_is_clear_floor_on_the_project_map(self):
        import numpy as np
        from warehouse_pathfinding.map_io import load_map_yaml
        from warehouse_pathfinding.planner import build_cost_grid, plan
        from warehouse_pathfinding.zones import load_zones
        grid = load_map_yaml(ROOT / 'maps/warehouse_map_clean.yaml')
        zones = load_speed_zones(ROOT / 'src/pathfinding/config/speed_zones.yaml', 'clearpath')
        self.assertEqual(len(zones), 1)
        self.assertEqual(zones[0].max_speed, 0.3)
        self.assertTrue(zones[0].contains(-5, -13))
        xs, ys = grid.cell_centres()
        mask = (abs(xs + 5) <= 1) & (abs(ys + 13) <= 2)
        self.assertTrue(np.all(grid.data[mask] == 0))
        keepouts = load_zones(ROOT / 'src/pathfinding/config/blackout_zones.yaml', 'clearpath')
        cost = build_cost_grid(grid, keepouts)
        points, message = plan(grid, cost, (-5, -9), (-5, -17))
        self.assertIsNotNone(points, message)


HAS_ROS = importlib.util.find_spec('rclpy') is not None
if HAS_ROS:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from test_navigation import pathfinder, pf
    from geometry_msgs.msg import PoseStamped


@unittest.skipUnless(HAS_ROS, 'source ROS Jazzy to test the follower')
class FollowerSpeedZoneTests(unittest.TestCase):
    def follower(self, enabled=True):
        node = pathfinder()
        base = node.P
        node.P = lambda name: enabled if name == 'speed_zones_enabled' else base(name)
        node.speed_zones = [SpeedZone('pickup_A_approach', (-5, -13), (2, 4), 0.3)]
        return node

    def run_route(self, enabled):
        node = self.follower(enabled)
        node.robot_pose = Mock(side_effect=[(-5, -9, 0), (-5, -12, 0),
                                           (-5, -14, 0), (-5, -16, 0), (-3, -17, 0)])
        node.scan_is_fresh = Mock(return_value=True)
        node.make_plan = Mock(return_value=([(-5, -9), (-3, -17)], 'ok'))
        node.path_blocked = Mock(return_value=False)
        node.too_close = Mock(return_value=False)
        node.cmd_pub = Mock()
        goal = PoseStamped()
        goal.pose.position.x, goal.pose.position.y = -3.0, -17.0
        goal.pose.orientation.w = 1.0
        handle = NS(request=NS(pose=goal), is_cancel_requested=False,
                    abort=Mock(), succeed=Mock(), publish_feedback=Mock())
        with patch.object(pf.rclpy, 'ok', return_value=True), patch.object(pf.time, 'sleep'):
            node.execute(handle)
        handle.succeed.assert_called_once()
        handle.abort.assert_not_called()
        commands = [call.args[0].twist.linear for call in node.cmd_pub.publish.call_args_list]
        speeds = [math.hypot(command.x, command.y) for command in commands]
        return node, speeds

    def test_follower_limits_the_entire_xy_velocity_and_resumes_after_exit(self):
        node, speeds = self.run_route(True)
        for actual, expected in zip(speeds, [0.5, 0.3, 0.3, 0.5], strict=True):
            self.assertAlmostEqual(actual, expected)
        status = [json.loads(call.args[0].data) for call in node.speed_status_pub.publish.call_args_list]
        self.assertEqual([item['zones'] for item in status], [[], ['pickup_A_approach'], []])

    def test_switching_zones_off_preserves_the_original_normal_speed(self):
        _node, speeds = self.run_route(False)
        for speed in speeds:
            self.assertAlmostEqual(speed, 0.5)

    def test_goal_approach_speed_is_not_increased_and_status_is_not_spammed(self):
        node = self.follower()
        self.assertEqual(node.apply_speed_zones(0.08, -5, -13), 0.08)
        self.assertEqual(node.apply_speed_zones(0.06, -5, -13), 0.06)
        node.speed_status_pub.publish.assert_called_once()


if __name__ == '__main__':
    unittest.main()
