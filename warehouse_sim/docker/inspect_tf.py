"""Sample both TF trees and query likely TF authorities without the ROS CLI daemon.

Endpoint discovery identifies nodes; frame samples identify edges. They do not
attribute each sample to a particular publisher on ROS versions without that
metadata. Read the EKF settings alongside the frame and endpoint reports.
"""
import time

import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from tf2_msgs.msg import TFMessage


def main():
    rclpy.init()
    node = Node('checkpoint_tf_inspection')
    frames = {}
    subscriptions = []
    requests = {}
    topics = []

    def callback(topic):
        def receive(message):
            for transform in message.transforms:
                key = (topic, transform.header.frame_id, transform.child_frame_id)
                stamp = transform.header.stamp.sec + transform.header.stamp.nanosec / 1e9
                if key not in frames:
                    frames[key] = [stamp, stamp, 1]
                else:
                    frames[key][1] = stamp
                    frames[key][2] += 1
        return receive

    # Match TransformListener's queue depth. Multiple static publishers can
    # deliver retained messages together when this diagnostic joins the graph.
    static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for robot in ('r100_0000', 'r100_0001'):
        for suffix, qos in (('tf', qos_profile_sensor_data), ('tf_static', static_qos),
                            ('simulation/ground_truth_tf', qos_profile_sensor_data)):
            topic = f'/{robot}/{suffix}'
            topics.append(topic)
            subscriptions.append(node.create_subscription(TFMessage, topic, callback(topic), qos))
        for name, parameters in (
                ('ekf_node', ['publish_tf', 'odom_frame', 'base_link_frame', 'world_frame', 'use_sim_time']),
                ('imu_filter_madgwick', ['publish_tf'])):
            path = f'/{robot}/{name}'
            requests[path] = [node.create_client(GetParameters, path + '/get_parameters'), parameters, None]

    print('Sampling TF and discovering publishers for 12 wall-clock seconds...', flush=True)
    deadline = time.monotonic() + 12.0
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            for entry in requests.values():
                client, parameters, future = entry
                if future is None and client.service_is_ready():
                    entry[2] = client.call_async(GetParameters.Request(names=parameters))
            rclpy.spin_once(node, timeout_sec=0.1)

        for topic in topics:
            print(f'\n=== {topic} actual publisher endpoints ===')
            endpoints = node.get_publishers_info_by_topic(topic)
            if not endpoints:
                print('NO PUBLISHERS DISCOVERED')
            for endpoint in endpoints:
                print(endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name)
            print('Observed edges: parent -> child; first/last simulation stamp; samples')
            observed = False
            for (name, parent, child), (first, last, count) in sorted(frames.items()):
                if name == topic:
                    observed = True
                    print(f'  {parent} -> {child}; {first:.9f} / {last:.9f}; {count}')
            if not observed:
                print('No samples on optional diagnostic bridge output' if
                      topic.endswith('/simulation/ground_truth_tf') else 'NO TF MESSAGES RECEIVED')

        fields = {1: 'bool_value', 2: 'integer_value', 3: 'double_value', 4: 'string_value'}
        for name, (_client, parameters, future) in requests.items():
            print(f'\n=== {name} live parameters ===')
            if future is None or not future.done():
                print('PARAMETER SERVICE DID NOT RESPOND')
                continue
            try:
                response = future.result()
                for parameter, value in zip(parameters, response.values):
                    print(f'{parameter}: {getattr(value, fields[value.type]) if value.type in fields else "not set"}')
            except Exception as error:
                print(f'PARAMETER QUERY FAILED: {error}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
