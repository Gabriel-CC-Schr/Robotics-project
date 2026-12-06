"""Velodyne obstacles, BLOCKED/REPLANNING states and per-robot wait times.

Same approach as test_navigation.py: real node methods with fake ROS plumbing,
no ROS graph or Gazebo. Source ROS Jazzy first.
"""
import json
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.time import Time
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_navigation import pathfinder, pf  # noqa: E402
from test_dispatcher import dispatcher  # noqa: E402
from test_launch import includes, load_launch  # noqa: E402


def with_params(node, **extra):
    base = node.P
    node.P = lambda name: extra[name] if name in extra else base(name)
    return node


def goal_handle(x=2.0):
    goal = PoseStamped()
    goal.pose.position.x = x
    goal.pose.orientation.w = 1.0
    return NS(request=NS(pose=goal), is_cancel_requested=False,
              abort=Mock(), succeed=Mock(), publish_feedback=Mock())


def states(node):
    """Published nav_state values, with consecutive repeats collapsed."""
    seen = [json.loads(call.args[0].data)['state'] for call in node.state_pub.publish.call_args_list]
    return [s for i, s in enumerate(seen) if i == 0 or s != seen[i - 1]]


class CloudTests(unittest.TestCase):
    def test_filter_keeps_obstacles_and_drops_floor_body_and_ceiling(self):
        xy = np.array([[2.0, 0.0], [2.0, 0.0], [0.1, 0.1], [2.0, 0.0]])
        z = np.array([0.8, 0.0, 0.5, 2.5])
        keep = pf.filter_cloud(xy, z, 0.10, 1.80, (0.45, 0.40))
        self.assertEqual(keep.tolist(), [True, False, False, False])

    def test_cloud_points_become_2d_obstacles(self):
        node = with_params(pathfinder(), cloud_min_z=0.10, cloud_max_z=1.80)
        node.tf_buffer = Mock()
        mount = TransformStamped()
        mount.transform.translation.z = 0.4  # Velodyne height in robot.yaml
        mount.transform.rotation.w = 1.0
        node.tf_buffer.lookup_transform.return_value = mount
        header = Header(frame_id='lidar3d_0_laser', stamp=Time(seconds=9.9).to_msg())
        cloud = point_cloud2.create_cloud_xyz32(header, [
            (2.0, 0.0, 0.0),     # person/box ahead at sensor height: kept
            (2.0, 0.0, -0.4),    # floor: dropped
            (0.1, 0.0, 0.0),     # the robot's own body: dropped
            (2.0, 0.0, 2.0),     # ceiling: dropped
            (2.01, 0.01, 0.1),   # same 5 cm cell as the first point: merged
        ])
        node.on_cloud(cloud)
        np.testing.assert_allclose(node.cloud_robot, [[2.0, 0.0]], atol=0.02)
        np.testing.assert_allclose(node.cloud_xy, [[2.0, 0.0]], atol=0.02)
        self.assertIsNotNone(node.cloud_received)

    def test_stale_cloud_is_ignored_but_fresh_cloud_is_merged(self):
        node = pathfinder()
        node.scan_xy = np.array([[1.0, 0.0]])
        node.cloud_xy = np.array([[3.0, 0.0]])
        with patch.object(pf.time, 'monotonic', return_value=100.0):
            node.cloud_received = 99.5
            self.assertEqual(len(node.obstacles('map')), 2)
            node.cloud_received = 90.0
            self.assertEqual(len(node.obstacles('map')), 1)


class BlockedTests(unittest.TestCase):
    def run_goal(self, node, poses, monotonic):
        node.robot_pose = Mock(side_effect=poses)
        node.scan_is_fresh = Mock(return_value=True)
        node.make_plan = Mock(return_value=([(0, 0), (2, 0)], 'ok'))
        node.too_close = Mock(return_value=False)
        node.cmd_pub = Mock()
        handle = goal_handle()
        with patch.object(pf.rclpy, 'ok', return_value=True), \
             patch.object(pf.time, 'sleep'), \
             patch.object(pf.time, 'monotonic', side_effect=monotonic):
            result = node.execute(handle)
        return handle, result

    def test_waits_for_obstacle_then_replans_around_it(self):
        node = pathfinder()
        node.path_blocked = Mock(side_effect=[True, True])
        # Cycle 1 plans; 2 sees the obstacle and waits; 3 has waited 2.5 s >= block_wait
        # and replans; 4 has arrived.
        handle, _ = self.run_goal(node, [(0, 0, 0)] * 3 + [(2, 0, 0)],
                                  [0.0, 1.0, 1.0, 3.5, 3.5])
        handle.succeed.assert_called_once()
        self.assertEqual(node.make_plan.call_count, 2)
        self.assertEqual(states(node), ['MOVING', 'BLOCKED', 'REPLANNING', 'IDLE'])

    def test_short_block_does_not_replan(self):
        node = pathfinder()
        node.path_blocked = Mock(side_effect=[True, False])
        # The obstacle (a person walking past) is gone after 0.5 s.
        handle, _ = self.run_goal(node, [(0, 0, 0)] * 3 + [(2, 0, 0)],
                                  [0.0, 1.0, 1.0, 1.5])
        handle.succeed.assert_called_once()
        self.assertEqual(node.make_plan.call_count, 1)
        self.assertEqual(states(node), ['MOVING', 'BLOCKED', 'MOVING', 'IDLE'])

    def test_obstacle_that_never_moves_fails_after_blocked_timeout(self):
        node = pathfinder()
        node.path_blocked = Mock(return_value=True)
        handle, result = self.run_goal(node, [(0, 0, 0)] * 5,
                                       [0.0, 1.0, 1.0, 25.0, 25.0, 50.0, 50.0, 70.0, 70.0])
        handle.abort.assert_called_once()
        handle.succeed.assert_not_called()
        self.assertIn('Blocked', result.error_msg)
        self.assertEqual(states(node)[-1], 'FAILED')


class SafetyStopTests(unittest.TestCase):
    def test_stop_only_for_obstacles_in_the_corridor_ahead(self):
        node = with_params(pathfinder(), stop_distance=1.0)  # robot_radius 0.45 from the helper
        cases = [([0.95, 0.1], (0.5, 0.0), True),    # person straight ahead
                 ([0.3, 0.9], (0.5, 0.0), False),    # shelf beside the robot
                 ([0.7, 0.6], (0.5, 0.0), False),    # ahead but outside the robot's width
                 ([-0.95, 0.0], (0.5, 0.0), False),  # behind
                 ([0.1, 0.95], (0.0, 0.5), True),    # strafing left toward a person
                 ([1.5, 0.0], (0.5, 0.0), False)]    # beyond stop_distance
        for point, (vx, vy), expected in cases:
            with self.subTest(point=point, direction=(vx, vy)):
                node.scan_robot = np.array([point])
                self.assertEqual(node.too_close(vx, vy), expected)


class FleetStateTests(unittest.TestCase):
    def test_robot_nav_state_is_tracked_and_bad_messages_ignored(self):
        node = dispatcher()
        robot = node.robots['r100_0000']
        self.assertEqual(robot.nav_state, 'unknown')
        node.on_nav_state('r100_0000', String(data=json.dumps({'state': 'BLOCKED', 'reason': 'x'})))
        self.assertEqual(robot.nav_state, 'BLOCKED')
        node.publish_status.assert_called_once()
        for bad in ('not json', '"just a string"'):
            node.on_nav_state('r100_0000', String(data=bad))
        self.assertEqual(robot.nav_state, 'BLOCKED')

    def test_each_robot_gets_a_different_block_wait(self):
        _base, first, second = includes(load_launch('two_robot_nav.launch.py'))
        self.assertEqual(first[1]['block_wait'], '2.0')
        self.assertEqual(second[1]['block_wait'], '5.0')


if __name__ == '__main__':
    unittest.main()
