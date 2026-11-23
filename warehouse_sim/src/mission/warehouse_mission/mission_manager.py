"""mission_manager: exposes the Deliver action and turns it into two Nav2
NavigateToPose goals (pickup, then drop-off). Runs inside the robot namespace,
so every name below is relative (e.g. /r100_0000/navigate_to_pose).

Interfaces
  action server  deliver            warehouse_interfaces/action/Deliver
  action client  navigate_to_pose   nav2_msgs/action/NavigateToPose
  publisher      mission/status     std_msgs/String
  publisher      initialpose        geometry_msgs/PoseWithCovarianceStamped (once)
"""
import math
import threading

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from warehouse_interfaces.action import Deliver


def _yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        self.declare_parameter('station_names', ['pickup_A', 'delivery_B'])
        self.declare_parameter('station_poses', [0.0, -7.65, -1.5708, 0.0, 7.65, 1.5708])
        self.declare_parameter('publish_initial_pose', True)
        self.declare_parameter('initial_pose', [0.0, -5.5, 1.5708])

        names = self.get_parameter('station_names').value
        poses = list(self.get_parameter('station_poses').value)
        if len(poses) != 3 * len(names):
            raise ValueError('station_poses must hold 3 values (x, y, yaw) per station')
        self.stations = {n: poses[3 * i:3 * i + 3] for i, n in enumerate(names)}
        self._goal_lock = threading.Lock()
        self.busy = False
        self._nav_handle = None
        self._cancel_requested = False

        cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, 'mission/status', latched)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=cb)
        self.server = ActionServer(self, Deliver, 'deliver', self._execute,
                                   goal_callback=self._on_goal,
                                   cancel_callback=self._on_cancel,
                                   callback_group=cb)

        if self.get_parameter('publish_initial_pose').value:
            self.init_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
            self._init_timer = self.create_timer(2.0, self._publish_initial_pose)

        self._status('idle')
        self.get_logger().info(f'Ready. Stations: {", ".join(self.stations)}')

    # ------------------------------------------------------------------ utils
    def _status(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info(f'status: {text}')

    def _pose(self, xyyaw):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(xyyaw[0]), float(xyyaw[1])
        (p.pose.orientation.x, p.pose.orientation.y,
         p.pose.orientation.z, p.pose.orientation.w) = _yaw_to_quat(float(xyyaw[2]))
        return p

    def _publish_initial_pose(self):
        # Publish once AMCL is listening, then stop.
        if self.init_pub.get_subscription_count() == 0:
            return
        msg = PoseWithCovarianceStamped()
        msg.header = self._pose([0, 0, 0]).header
        msg.pose.pose = self._pose(self.get_parameter('initial_pose').value).pose
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.07
        self.init_pub.publish(msg)
        self.get_logger().info('Published initial pose for AMCL')
        self._init_timer.cancel()

    # ---------------------------------------------------------------- action
    def _on_goal(self, goal):
        for name in (goal.pickup, goal.dropoff):
            if name not in self.stations:
                self.get_logger().error(f'Unknown station "{name}"')
                return GoalResponse.REJECT
        with self._goal_lock:
            if self.busy:
                self.get_logger().warn('Rejecting goal: mission already running')
                return GoalResponse.REJECT
            self.busy = True
            self._cancel_requested = False
        return GoalResponse.ACCEPT

    def _on_cancel(self, handle):
        with self._goal_lock:
            self._cancel_requested = True
            if self._nav_handle is not None:
                self._nav_handle.cancel_goal_async()
        return CancelResponse.ACCEPT

    async def _go_to(self, station, phase, handle):
        fb = Deliver.Feedback(phase=phase)

        def relay(nav_fb):
            fb.distance_remaining = float(nav_fb.feedback.distance_remaining)
            handle.publish_feedback(fb)

        self._status(f'{phase}:{station}')
        nav_goal = NavigateToPose.Goal(pose=self._pose(self.stations[station]))
        nav_handle = await self.nav.send_goal_async(nav_goal, feedback_callback=relay)
        if not nav_handle.accepted:
            return False, f'Nav2 rejected goal to {station}'
        with self._goal_lock:
            self._nav_handle = nav_handle
            # Cancellation may arrive while the goal request is in flight.
            if self._cancel_requested or handle.is_cancel_requested:
                nav_handle.cancel_goal_async()
        try:
            result = await nav_handle.get_result_async()
        finally:
            with self._goal_lock:
                self._nav_handle = None
        # action_msgs/GoalStatus: 4 = SUCCEEDED
        if result.status != 4:
            return False, f'Navigation to {station} ended with status {result.status}'
        return True, ''

    async def _execute(self, handle):
        self.busy = True
        goal = handle.request
        try:
            if not self.nav.wait_for_server(timeout_sec=10.0):
                handle.abort()
                return Deliver.Result(success=False, message='Nav2 not available')
            for station, phase in ((goal.pickup, 'to_pickup'), (goal.dropoff, 'to_dropoff')):
                if self._cancel_requested or handle.is_cancel_requested:
                    handle.canceled()
                    self._status('canceled')
                    return Deliver.Result(success=False, message='canceled')
                ok, msg = await self._go_to(station, phase, handle)
                if self._cancel_requested or handle.is_cancel_requested:
                    handle.canceled()
                    self._status('canceled')
                    return Deliver.Result(success=False, message='canceled')
                if not ok:
                    self._status(f'failed: {msg}')
                    handle.abort()
                    return Deliver.Result(success=False, message=msg)
                if phase == 'to_pickup':
                    handle.publish_feedback(Deliver.Feedback(phase='at_pickup'))
                    self._status(f'at_pickup:{station}')
            self._status('delivered')
            handle.succeed()
            return Deliver.Result(success=True, message=f'{goal.pickup} -> {goal.dropoff} done')
        finally:
            self._status('idle')
            with self._goal_lock:
                self.busy = False


def main():
    rclpy.init()
    node = MissionManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
