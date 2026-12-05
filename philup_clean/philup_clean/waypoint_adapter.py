#!/usr/bin/env python3
"""Run a coverage route from coverage_planner.

The route is a list of waypoints. Every waypoint with action 'dropoff' is a
trip home to empty the bin: the waypoints before it are driven with Nav2's
FollowWaypoints, then the robot navigates to the dropoff pose (home, facing
the ramp) and runs the yeehaw climb/tip/roll-down.

  - Mid-route drop-offs: after yeehaw the robot reverses back to home and
    re-localizes there, then carries on with the next part of the route.
  - The last drop-off ends the run (eyes: party).

Old route files with a single final 'dropoff' behave exactly as before.
"""
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import FollowWaypoints, NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from std_msgs.msg import String, Int32
import RPi.GPIO as GPIO
from philup_clean.yeehaw import Yeehaw


def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def make_pose(node, wp):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = node.get_clock().now().to_msg()
    p.pose.position.x = wp['x']
    p.pose.position.y = wp['y']
    _, _, z, w = yaw_to_quat(wp.get('yaw', 0.0))
    p.pose.orientation.z = z
    p.pose.orientation.w = w
    return p


class WaypointAdapter(Node):
    def __init__(self, waypoints_path):
        super().__init__('waypoint_adapter')
        self._follow = ActionClient(self, FollowWaypoints, 'follow_waypoints')
        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self._initpose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        # eyes: transient local so eyes_node gets the latest pattern even
        # if it starts (or reconnects) after we publish
        eyes_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._eyes = self.create_publisher(String, 'eyes', eyes_qos)
        # ramp tip servo for the drop-off (same topic yeehaw_node uses)
        self._servo = self.create_publisher(Int32, '/ramp_servo', 10)
        # One Yeehaw for the whole run: it owns the /odom subscription and the
        # switch GPIO, so don't recreate it per drop-off.
        self._yeehaw = Yeehaw(self._cmd, self._servo, self.get_logger(), node=self)

        with open(waypoints_path) as f:
            wps = json.load(f)
        if not wps or wps[-1].get('action') != 'dropoff':
            raise ValueError('Route must end with a dropoff waypoint')
        # split into legs, each ending in a drop-off
        self._legs, leg = [], []
        for wp in wps:
            if wp.get('action') == 'dropoff':
                self._legs.append((leg, wp))
                leg = []
            else:
                leg.append(wp)

    def _set_eyes(self, pattern):
        self._eyes.publish(String(data=pattern))
        self.get_logger().info(f'Eyes: {pattern}')

    def _send_and_wait(self, client, goal):
        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected')
            return None
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return result_future.result()

    def _relocalize(self, wp):
        """Tell AMCL we're at the drop-off pose again (the climb tilts the
        lidar and slips the wheels, so its estimate can drift)."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = wp['x']
        msg.pose.pose.position.y = wp['y']
        _, _, z, w = yaw_to_quat(wp.get('yaw', 0.0))
        msg.pose.pose.orientation.z = z
        msg.pose.pose.orientation.w = w
        msg.pose.covariance[0] = 0.05
        msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.03
        for _ in range(3):
            self._initpose.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.1)
        time.sleep(1.0)  # let AMCL settle before planning again
        self.get_logger().info('Re-localized at home')

    def run(self):
        self.get_logger().info('Waiting for Nav2...')
        self._follow.wait_for_server()
        self._nav.wait_for_server()
        time.sleep(3.0)

        n = len(self._legs)
        self.get_logger().info(f'Route: {n} leg(s), {n - 1} mid-route drop-off(s)')
        for i, (leg, dropoff) in enumerate(self._legs, 1):
            last = i == n
            if leg:
                goal = FollowWaypoints.Goal()
                goal.poses = [make_pose(self, wp) for wp in leg]
                self.get_logger().info(f'Leg {i}/{n}: sending {len(goal.poses)} waypoints')
                self._set_eyes('searching')
                self._send_and_wait(self._follow, goal)
                self.get_logger().info(f'Leg {i}/{n} done')

            self.get_logger().info('Navigating to ramp...')
            nav_goal = NavigateToPose.Goal()
            nav_goal.pose = make_pose(self, dropoff)
            res = self._send_and_wait(self._nav, nav_goal)
            if res is None or res.status != GoalStatus.STATUS_SUCCEEDED:
                # never climb from an unknown spot - that's how we hit walls
                self.get_logger().error('Could not reach the ramp - stopping the run '
                                        '(drive it home and run yeehaw_node by hand)')
                self._set_eyes('lost')
                return

            self.get_logger().info('At ramp, running dropoff')
            self._set_eyes('ramp')
            start = self._yeehaw.pose()
            self._yeehaw.run()
            self._cmd.publish(Twist())

            if not last:
                self._yeehaw.reverse_to(start)
                self._relocalize(dropoff)

        self._set_eyes('party')
        time.sleep(1.0)  # give the last eyes message time to go out


def main():
    rclpy.init()
    path = sys.argv[1] if len(sys.argv) > 1 else \
        '/home/philup/ros2_ws/src/philup_clean/map/waypoints.json'
    node = WaypointAdapter(path)
    try:
        node.run()
    finally:
        node._cmd.publish(Twist())
        GPIO.cleanup()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
