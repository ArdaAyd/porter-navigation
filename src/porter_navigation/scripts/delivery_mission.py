#!/usr/bin/env python3
"""Visit the depot's delivery stations in order with Nav2's NavigateToPose action."""

import math
import signal

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions

RESULTS = {
    GoalStatus.STATUS_SUCCEEDED: 'reached',
    GoalStatus.STATUS_ABORTED: 'aborted',
    GoalStatus.STATUS_CANCELED: 'canceled',
}


class DeliveryMission(Node):
    """Send one NavigateToPose goal per station and report how each leg went."""

    def __init__(self):
        super().__init__('delivery_mission')
        self.route = self.declare_parameter('route', Parameter.Type.STRING_ARRAY).value
        self.dwell_time = self.declare_parameter('dwell_time', 3.0).value
        self.stations = {}
        for name in self.route:
            pose = self.declare_parameter(f'stations.{name}', Parameter.Type.DOUBLE_ARRAY).value
            if pose is None or len(pose) != 3:
                raise ValueError(f'stations.{name} must be [x, y, yaw in degrees]')
            self.stations[name] = pose
        self.navigate = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.bt_state = self.create_client(GetState, 'bt_navigator/get_state')
        self.feedback = None
        self.interrupted = False

    def interrupt(self):
        """Ask every loop to stop; called from the Ctrl+C handler."""
        self.interrupted = True

    def running(self):
        """Return True while ROS is up and Ctrl+C has not been pressed."""
        return rclpy.ok() and not self.interrupted

    def now(self):
        """Return the simulation time in seconds."""
        return self.get_clock().now().nanoseconds / 1e9

    def sleep(self, seconds):
        """Wait in simulation time while still processing callbacks."""
        end = self.now() + seconds
        while self.running() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def wait_for_nav2(self):
        """Block until simulation time runs and Nav2 is active; False if interrupted."""
        while self.running() and self.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(self, timeout_sec=0.1)
        while self.running() and not self.bt_state.wait_for_service(timeout_sec=1.0):
            pass
        while self.running():
            future = self.bt_state.call_async(GetState.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            if future.done() and future.result().current_state.label == 'active':
                break
            self.get_logger().info('Waiting for Nav2 to become active')
            self.sleep(1.0)
        while self.running() and not self.navigate.wait_for_server(timeout_sec=1.0):
            pass
        return self.running()

    def goal(self, name):
        """Build the map-frame goal pose of a station."""
        x, y, yaw = self.stations[name]
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(math.radians(yaw) / 2)
        pose.pose.orientation.w = math.cos(math.radians(yaw) / 2)
        return pose

    def deliver(self, name):
        """Drive to one station and return (result, seconds, recoveries)."""
        self.feedback = None
        request = NavigateToPose.Goal(pose=self.goal(name))
        sent = self.navigate.send_goal_async(
            request, feedback_callback=lambda message: setattr(self, 'feedback', message.feedback))
        rclpy.spin_until_future_complete(self, sent)
        goal_handle = sent.result()
        if not goal_handle.accepted:
            return 'rejected', 0.0, 0
        started = self.now()
        self.get_logger().info(f'Heading to {name} at {self.stations[name]}')
        finished = goal_handle.get_result_async()
        last_report = started
        while self.running() and not finished.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.feedback and self.now() - last_report >= 5.0:
                last_report = self.now()
                self.get_logger().info(f'{name}: {self.feedback.distance_remaining:.1f} m to go')
        recoveries = self.feedback.number_of_recoveries if self.feedback else 0
        if not finished.done():
            self.get_logger().info('Interrupted, canceling the current goal')
            rclpy.spin_until_future_complete(
                self, goal_handle.cancel_goal_async(), timeout_sec=2.0)
            return 'canceled', self.now() - started, recoveries
        return RESULTS.get(finished.result().status, 'failed'), self.now() - started, recoveries

    def run(self):
        """Deliver to every station on the route and print a summary."""
        if not self.wait_for_nav2():
            return
        summary = []
        for name in self.route:
            if not self.running():
                break
            result, seconds, recoveries = self.deliver(name)
            summary.append((name, result, seconds, recoveries))
            self.get_logger().info(
                f'{name}: {result} after {seconds:.1f} s with {recoveries} recoveries')
            if result == 'reached':
                self.get_logger().info(f'Unloading at {name} for {self.dwell_time:.0f} s')
                self.sleep(self.dwell_time)
        reached = sum(1 for _, result, _, _ in summary if result == 'reached')
        self.get_logger().info(
            f'Mission finished: {reached} of {len(self.route)} stations reached')
        for name, result, seconds, recoveries in summary:
            self.get_logger().info(
                f'  {name:4s} {result:8s} {seconds:6.1f} s  {recoveries} recoveries')


def main():
    """Run the mission; Ctrl+C cancels the current goal so that Porter stops."""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DeliveryMission()
    signal.signal(signal.SIGINT, lambda signum, frame: node.interrupt())
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
