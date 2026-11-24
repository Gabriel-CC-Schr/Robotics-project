"""Submit an idempotent item request and wait for dispatcher acknowledgement."""
import argparse
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def wait_for_ack(node, item, payload, timeout=30.0):
    deadline = time.monotonic() + timeout
    last_send = None
    while rclpy.ok():
        snapshot = node.snapshot
        if snapshot is not None and item in snapshot.get('tasks', {}):
            return snapshot
        now = time.monotonic()
        if now >= deadline:
            break
        if (node.request_pub.get_subscription_count() > 0
                and (last_send is None or now - last_send >= 1.0)):
            # Stable IDs are reserved/deduplicated by the dispatcher before it
            # sends navigation, so lost acknowledgements cannot double assign.
            node.request_pub.publish(String(data=payload))
            last_send = now
        rclpy.spin_once(node, timeout_sec=0.1)
    raise TimeoutError('No dispatcher acknowledgement. Delivery is unconfirmed; '
                       'inspect status before using a new item ID.')


class TaskSubmitter(Node):
    def __init__(self):
        super().__init__('checkpoint_task_submitter')
        self.snapshot = None
        self.request_pub = self.create_publisher(String, '/fleet/tasks', 10)
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/fleet/status', self.on_status, qos)

    def on_status(self, message):
        try:
            snapshot = json.loads(message.data)
            if isinstance(snapshot, dict) and isinstance(snapshot.get('tasks'), dict):
                self.snapshot = snapshot
        except (ValueError, TypeError):
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('item')
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    args = parser.parse_args()
    from warehouse_mission.fleet_dispatcher import parse_task
    payload = json.dumps({'item': args.item, 'x': args.x, 'y': args.y})
    try:
        parse_task(payload)
    except (ValueError, TypeError, OverflowError) as error:
        parser.error(str(error))
    rclpy.init(args=[])
    node = TaskSubmitter()
    try:
        print(f'Waiting for dispatcher acknowledgement of {args.item}...', flush=True)
        snapshot = wait_for_ack(node, args.item, payload)
        task = snapshot['tasks'][args.item]
        print(json.dumps({'item': args.item, **task}, indent=2), flush=True)
        print('Acknowledged by dispatcher. Use status-once to track arrival.', flush=True)
        if task['state'] in ('rejected', 'failed', 'canceled', 'uncertain'):
            raise SystemExit(1)
    except TimeoutError as error:
        raise SystemExit(str(error))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
