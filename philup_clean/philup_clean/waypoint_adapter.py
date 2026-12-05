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

Debug logging (run_logger.py): a start line and a summary per waypoint
(overshoot, degrees turned, time spinning in place) and a 10 Hz CSV under
~/philup_logs/ for tools/plot_waypoints.py --track.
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
from philup_clean.run_logger import RunLogger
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
        self.runlog = RunLogger(self)

        with open(waypoints_path) as f:
            wps = json.load(f)
        if not wps or wps[-1].get('action') != 'dropoff':
            raise ValueError('Route must end with a dropoff waypoint')
        # split into legs, each ending in a drop-off; remember each leg's
        # index in the route file so logs match the plot's waypoint numbers
        self._legs, leg, first = [], [], 0
        for i, wp in enumerate(wps):
            if wp.get('action') == 'dropoff':
                self._legs.append((first, leg, wp))
                leg, first = [], i + 1
            else:
                leg.append(wp)

    def _set_eyes(self, pattern):
        self._eyes.publish(String(data=pattern))
        self.get_logger().info(f'Eyes: {pattern}')

    def _send_and_wait(self, client, goal, feedback_callback=None):
        send_future = client.send_goal_async(goal, feedback_callback=feedback_callback)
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
        p = make_pose(self, wp)
        msg.header = p.header
        msg.pose.pose = p.pose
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
        for i, (first, leg, dropoff) in enumerate(self._legs, 1):
            if leg:
                goal = FollowWaypoints.Goal()
                goal.poses = [make_pose(self, wp) for wp in leg]
                self.get_logger().info(f'Leg {i}/{n}: sending {len(goal.poses)} waypoints '
                                       f'(route #{first}-#{first + len(leg) - 1})')
                self._set_eyes('searching')
                current = [None]

                def on_feedback(fb, leg=leg, first=first, current=current):
                    k = fb.feedback.current_waypoint
                    if k != current[0] and 0 <= k < len(leg):
                        current[0] = k
                        self.runlog.begin(f'wp #{first + k}', leg[k])

                res = self._send_and_wait(self._follow, goal, on_feedback)
                self.runlog.end()
                missed = list(res.result.missed_waypoints) if res else []
                self.get_logger().info(
                    f'Leg {i}/{n} done' + (f' - Nav2 skipped route #{[first + k for k in missed]}'
                                           if missed else ''))

            self.get_logger().info('Navigating to ramp...')
            nav_goal = NavigateToPose.Goal()
            nav_goal.pose = make_pose(self, dropoff)
            self.runlog.begin('ramp', dropoff)
            res = self._send_and_wait(self._nav, nav_goal)
            self.runlog.end()
            if res is None or res.status != GoalStatus.STATUS_SUCCEEDED:
                # never climb from an unknown spot - that's how we hit walls
                self.get_logger().error('Could not reach the ramp - stopping the run '
                                        '(drive it home and run yeehaw_node by hand)')
                self._set_eyes('lost')
                return

            # Nav2 calls the goal reached within yaw_goal_tolerance (0.5 rad =
            # 28.6 deg), so square up to the saved ramp heading before climbing
            off = self.runlog.heading_check('At ramp', dropoff) or 0.0
            if abs(off) > math.radians(45):
                self.get_logger().error('Heading too far off to trust - not climbing')
                self._set_eyes('lost')
                return
            self.get_logger().info('At ramp, running dropoff')
            self._set_eyes('ramp')
            mid_route = i < n
            self.runlog.begin('yeehaw', dropoff)
            self._yeehaw.run(back_to_start=mid_route, yaw_offset=-off)
            self.runlog.end()
            self._cmd.publish(Twist())
            if mid_route:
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
        node.runlog.close()
        GPIO.cleanup()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
