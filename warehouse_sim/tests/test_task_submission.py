"""Request delivery requires application acknowledgement, not a publish print."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('task_submission', ROOT / 'docker/submit_task.py')
submission = importlib.util.module_from_spec(spec)
spec.loader.exec_module(submission)


class TaskSubmissionTests(unittest.TestCase):
    def exercise(self, acknowledge_after=None, existing=None, subscribers=1):
        node = NS(snapshot=existing, request_pub=Mock())
        node.request_pub.get_subscription_count.return_value = subscribers
        now = [0.0]
        def spin(*args, **kwargs):
            now[0] += 0.6
            if acknowledge_after and node.request_pub.publish.call_count >= acknowledge_after:
                node.snapshot = {'tasks': {'item-001': {'robot': 'r100_0000', 'state': 'navigating'}}}
        with patch.object(submission.rclpy, 'ok', return_value=True), \
             patch.object(submission.rclpy, 'spin_once', side_effect=spin), \
             patch.object(submission.time, 'monotonic', side_effect=lambda: now[0]):
            try:
                result = submission.wait_for_ack(node, 'item-001', '{"item":"item-001","x":0,"y":4}', timeout=3)
            except TimeoutError:
                result = None
        return node, result

    def test_missed_first_request_is_retried_with_same_payload_until_acknowledged(self):
        node, result = self.exercise(acknowledge_after=2)
        self.assertEqual(result['tasks']['item-001']['state'], 'navigating')
        self.assertEqual(node.request_pub.publish.call_count, 2)
        self.assertEqual(node.request_pub.publish.call_args_list[0].args[0].data,
                         node.request_pub.publish.call_args_list[1].args[0].data)

    def test_existing_task_is_reported_without_publishing_again(self):
        existing = {'tasks': {'item-001': {'robot': 'r100_0000', 'state': 'succeeded'}}}
        node, result = self.exercise(existing=existing)
        self.assertIs(result, existing)
        node.request_pub.publish.assert_not_called()

    def test_publishing_without_acknowledgement_is_not_reported_as_success(self):
        node, result = self.exercise()
        self.assertGreater(node.request_pub.publish.call_count, 0)
        self.assertIsNone(result)

    def test_no_matching_dispatcher_subscription_does_not_publish(self):
        node, result = self.exercise(subscribers=0)
        node.request_pub.publish.assert_not_called()
        self.assertIsNone(result)
