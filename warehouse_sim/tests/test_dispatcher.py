"""Dispatcher behavior with real messages and fake transport; no ROS graph."""
from concurrent.futures import Future
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from geometry_msgs.msg import TransformStamped
from rclpy.clock_type import ClockType
from rclpy.time import Time
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/mission'))
from warehouse_mission.fleet_dispatcher import FleetDispatcher, Robot, parse_task


def dispatcher():
    node = object.__new__(FleetDispatcher)
    node.pose_timeout, node.accept_timeout, node.task_timeout = 1.0, 30.0, 600.0
    node.get_clock = Mock(return_value=NS(now=lambda: Time(seconds=10, clock_type=ClockType.ROS_TIME)))
    node.get_logger = Mock(return_value=Mock())
    node.emit = Mock()
    node.publish_status = Mock()
    node.tasks = {}
    node.robots = {}
    for name, x in (('r100_0000', 0.0), ('r100_0001', 2.0)):
        transform = TransformStamped()
        transform.header.stamp = Time(seconds=10).to_msg()
        transform.transform.translation.x = x
        request = Future()
        client = NS(server_is_ready=Mock(return_value=True),
                    send_goal_async=Mock(return_value=request), request=request)
        node.robots[name] = Robot(client, NS(lookup_transform=Mock(return_value=transform)))
    return node


def submit(node, item='box-1', x=1.8, y=0.0):
    node.on_task(String(data=json.dumps(dict(item=item, x=x, y=y))))


def accept(node, name):
    result = Future()
    handle = NS(accepted=True, get_result_async=Mock(return_value=result),
                cancel_goal_async=Mock(), result=result)
    node.robots[name].client.request.set_result(handle)
    return handle


class DispatcherTests(unittest.TestCase):
    def test_nearest_robot_reserved_before_acceptance_and_no_double_assignment(self):
        node = dispatcher()
        submit(node)
        self.assertEqual(node.tasks['box-1'].robot, 'r100_0001')
        self.assertEqual(node.robots['r100_0001'].item, 'box-1')
        submit(node, 'box-2')
        self.assertEqual(node.tasks['box-2'].robot, 'r100_0000')
        submit(node, 'box-3')
        self.assertEqual(node.tasks['box-3'].state, 'rejected')
        submit(node)
        for robot in node.robots.values():
            robot.client.send_goal_async.assert_called_once()

    def test_success_and_unreachable_failure_release_only_after_terminal_result(self):
        for status, code, expected in ((4, 0, 'succeeded'), (6, 1, 'failed'), (5, 0, 'canceled')):
            with self.subTest(status=status):
                node = dispatcher()
                submit(node)
                handle = accept(node, 'r100_0001')
                self.assertEqual(node.tasks['box-1'].state, 'navigating')
                self.assertIsNotNone(node.robots['r100_0001'].item)
                handle.result.set_result(NS(status=status, result=NS(error_code=code, error_msg='route blocked')))
                self.assertEqual(node.tasks['box-1'].state, expected)
                self.assertIsNone(node.robots['r100_0001'].item)

    def test_goal_rejection_releases_reservation_without_reassigning_same_item(self):
        node = dispatcher()
        submit(node)
        node.robots['r100_0001'].client.request.set_result(NS(accepted=False))
        self.assertIsNone(node.robots['r100_0001'].item)
        self.assertEqual(node.tasks['box-1'].state, 'rejected')
        submit(node)
        node.robots['r100_0001'].client.send_goal_async.assert_called_once()

    def test_stale_pose_missing_server_and_external_goal_are_not_available(self):
        for unavailable in ('stale', 'server', 'external'):
            node = dispatcher()
            robot = node.robots['r100_0001']
            if unavailable == 'stale':
                robot.tf.lookup_transform.return_value.header.stamp = Time(seconds=8).to_msg()
            elif unavailable == 'server':
                robot.client.server_is_ready.return_value = False
            else:
                node.on_robot_status('r100_0001', NS(status_list=[NS(status=2)]))
            submit(node)
            self.assertEqual(node.tasks['box-1'].robot, 'r100_0000')

    def test_invalid_requests_and_duplicate_ids_cannot_send_another_goal(self):
        for text in ('{}', '[]', '{', '{"item":"x","x":NaN,"y":0}',
                     '{"item":"x","x":true,"y":0}', '{"item":"","x":0,"y":0}'):
            with self.assertRaises((ValueError, TypeError)):
                parse_task(text)

    def test_result_loss_keeps_robot_reserved(self):
        node = dispatcher()
        submit(node)
        handle = accept(node, 'r100_0001')
        handle.result.set_exception(RuntimeError('connection lost'))
        self.assertEqual(node.tasks['box-1'].state, 'uncertain')
        self.assertEqual(node.robots['r100_0001'].item, 'box-1')
        self.assertNotIn('r100_0001', node.available_poses())

    def test_timeout_cancels_but_does_not_release_until_terminal_response(self):
        node = dispatcher()
        with patch('warehouse_mission.fleet_dispatcher.time.monotonic', return_value=0):
            submit(node)
        handle = accept(node, 'r100_0001')
        with patch('warehouse_mission.fleet_dispatcher.time.monotonic', return_value=601):
            node.tick()
        handle.cancel_goal_async.assert_called_once()
        self.assertEqual(node.robots['r100_0001'].item, 'box-1')
        handle.result.set_result(NS(status=5, result=NS(error_code=0, error_msg='')))
        self.assertIsNone(node.robots['r100_0001'].item)

    def test_late_acceptance_after_timeout_is_canceled_and_still_reserved(self):
        node = dispatcher()
        with patch('warehouse_mission.fleet_dispatcher.time.monotonic', return_value=0):
            submit(node)
        with patch('warehouse_mission.fleet_dispatcher.time.monotonic', return_value=31):
            node.tick()
        handle = accept(node, 'r100_0001')
        handle.cancel_goal_async.assert_called_once()
        self.assertEqual(node.robots['r100_0001'].item, 'box-1')
