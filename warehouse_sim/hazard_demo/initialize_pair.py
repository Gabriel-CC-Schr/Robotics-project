#!/usr/bin/env python3
"""Initialize AMCL for the two chosen robot spawns via Nav2 SetInitialPose service.

Usage from the repository root, with ROS 2 Jazzy/workspace sourced:
    python3 warehouse_sim/hazard_demo/initialize_pair.py
"""
import argparse
import math
from pathlib import Path
import rclpy
from nav2_msgs.srv import SetInitialPose
from rclpy.node import Node
from rclpy.parameter import Parameter


def parse_env(path):
    pairs = {}
    for line in Path(path).read_text().splitlines():
        if not line.strip() or line.startswith('#'):
            continue
        key, value = line.split('=', 1)
        pairs[key] = float(value)
    return pairs


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pair', default='warehouse_sim/hazard_demo/selected_two_robot_flip.env')
    args = parser.parse_args()
    p = parse_env(args.pair)
    rclpy.init()
    node = Node('fleet_recording_initial_pose',
                parameter_overrides=[Parameter('use_sim_time', value=True)])
    ok = True
    try:
        for num, robot in ((1, 'r100_0000'), (2, 'r100_0001')):
            x, y = p[f'R{num}_X'], p[f'R{num}_Y']
            client = node.create_client(SetInitialPose, f'/{robot}/set_initial_pose')
            if not client.wait_for_service(timeout_sec=15.):
                print(f'ERROR: {robot}: set_initial_pose service unavailable')
                ok = False
                continue
            req = SetInitialPose.Request()
            req.pose.header.frame_id = 'map'
            req.pose.header.stamp = node.get_clock().now().to_msg()
            req.pose.pose.pose.position.x = x
            req.pose.pose.pose.position.y = y
            req.pose.pose.pose.orientation.w = 1.
            req.pose.pose.covariance[0] = 0.25
            req.pose.pose.covariance[7] = 0.25
            req.pose.pose.covariance[35] = 0.06854
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=15.)
            if not future.done() or future.exception():
                print(f'ERROR: {robot}: initial pose call failed or timed out')
                ok = False
            else:
                print(f'{robot}: initialization sent for ({x:.2f}, {y:.2f}); '
                      'verify map->base_link before sending any goal')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(run())
