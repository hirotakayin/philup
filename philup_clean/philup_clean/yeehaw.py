import RPi.GPIO as GPIO
import math
import time
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32

SWITCH_PIN = 17
REV_SPEED = -0.16
REV_DISTANCE_M = 0.65
YAW_DEADBAND_RAD = 0.14  # ~8 deg


class Yeehaw:
    def __init__(self, cmd_pub, servo_pub, logger, node=None):
        self._pub = cmd_pub
        self._servo_pub = servo_pub
        self._log = logger
        self._node = node
        self._x = None
        self._y = None
        self._yaw = None
        if self._node is not None:
            self._node.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        GPIO.setmode(GPIO.BCM)
        GPIO.setup(SWITCH_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)

    def _odom_cb(self, msg):
        self._x = msg.pose.pose.position.x
        self._y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self._yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _spin_step(self, dt):
        if self._node is not None:
            import rclpy
            end = time.time() + dt
            rclpy.spin_once(self._node, timeout_sec=dt)
            while time.time() < end:
                rclpy.spin_once(self._node, timeout_sec=0.0)
        else:
            time.sleep(dt)

    def _reverse_cmd(self, target_yaw):
        """Twist for backing down the ramp line, steering back onto target_yaw."""
        from geometry_msgs.msg import Twist
        msg = Twist()
        msg.linear.x = REV_SPEED
        if self._yaw is not None:
            err = self._angle_diff(target_yaw, self._yaw)
            if abs(err) > YAW_DEADBAND_RAD:
                msg.angular.z = max(-0.50, min(0.50, 2.0 * err))
        return msg

    def _set_servo(self, angle):
        msg = Int32()
        msg.data = angle
        self._servo_pub.publish(msg)

    def _angle_diff(self, target, current):
        return math.atan2(math.sin(target - current), math.cos(target - current))

    def _switch_pressed(self):
        if GPIO.input(SWITCH_PIN) == GPIO.LOW:
            time.sleep(0.01)
            return GPIO.input(SWITCH_PIN) == GPIO.LOW
        return False

    def _pulse_drive(self, linear_x, duration, target_yaw, attempt):
        from geometry_msgs.msg import Twist
        end = time.time() + duration
        while time.time() < end:
            if linear_x > 0 and self._switch_pressed():
                return True
            msg = Twist()
            err = self._angle_diff(target_yaw, self._yaw) if self._yaw is not None else 0.0
            if linear_x > 0:
                msg.linear.x = max(0.08, linear_x - 0.14 * abs(err))
            else:
                msg.linear.x = linear_x
            if self._yaw is not None:
                if linear_x < 0:
                    if err > 0.02:
                        msg.angular.z = min(0.85, max(0.20, 2.8 * err))
                    elif err < -0.02:
                        msg.angular.z = max(-0.85, min(-0.20, 2.8 * err))
                    else:
                        msg.angular.z = 0.0
                else:
                    msg.angular.z = max(-1.1, min(1.1, 3.5 * err))
            self._pub.publish(msg)
            self._spin_step(0.05)
        for _ in range(3):
            self._pub.publish(Twist())
            self._spin_step(0.05)
        return False

    def _recover_from_wall(self, target_yaw, attempt, reason='wall stall'):
        from geometry_msgs.msg import Twist
        self._log.warn(f'{reason} - running 2x back(1.0s)/forward(0.8s) alignment cycles')
        for _ in range(4):
            self._pub.publish(Twist())
            self._spin_step(0.05)

        for cycle in range(2):
            self._pulse_drive(-0.09, 1.00, target_yaw, attempt + cycle)
            if self._switch_pressed():
                return True
            if cycle == 0:
                if self._pulse_drive(0.13, 0.80, target_yaw, attempt + cycle):
                    return True
        return False

    def _climb_to_switch(self, target_yaw, realign=False):
        from geometry_msgs.msg import Twist
        climb_start_t = time.time()
        check_t = climb_start_t
        log_t = climb_start_t
        check_x = self._x
        check_y = self._y
        yaw_bad_since = None
        recoveries = 0

        while not self._switch_pressed():
            msg = Twist()
            err = self._angle_diff(target_yaw, self._yaw) if self._yaw is not None else 0.0
            msg.linear.x = max(0.10, 0.22 - 0.15 * abs(err))
            if self._yaw is not None:
                msg.angular.z = max(-1.1, min(1.1, 3.2 * err))
            self._pub.publish(msg)
            self._spin_step(0.05)

            if self._switch_pressed():
                break

            now = time.time()
            if (now - log_t) >= 0.5:
                yaw_str = f'{math.degrees(err):.1f} deg' if self._yaw is not None else 'NONE'
                self._log.info(f'[climb] err={yaw_str} | elapsed={now - climb_start_t:.1f}s | rec={recoveries}')
                log_t = now

            if (now - climb_start_t) >= 3.5:
                recoveries += 1
                hit = self._recover_from_wall(
                    target_yaw,
                    recoveries,
                    reason=f'climb timeout ({now - climb_start_t:.1f}s without switch)',
                )
                climb_start_t = time.time()
                check_t = climb_start_t
                check_x = self._x
                check_y = self._y
                yaw_bad_since = None
                if hit:
                    break
                continue

            if self._yaw is not None and abs(err) > 0.087 and (now - climb_start_t) >= 2.0:
                if yaw_bad_since is None:
                    yaw_bad_since = now
                elif (now - yaw_bad_since) >= 1.0:
                    recoveries += 1
                    hit = self._recover_from_wall(
                        target_yaw,
                        recoveries,
                        reason=f'yaw stuck off ({math.degrees(err):.1f} deg) after forward drive',
                    )
                    climb_start_t = time.time()
                    yaw_bad_since = None
                    check_t = climb_start_t
                    check_x = self._x
                    check_y = self._y
                    if hit:
                        break
                    continue
            else:
                yaw_bad_since = None

            if self._x is not None and check_x is not None and (now - check_t) >= 0.65 and (now - climb_start_t) >= 2.0:
                dx = self._x - check_x
                dy = self._y - check_y
                fwd_dist = dx * math.cos(target_yaw) + dy * math.sin(target_yaw)
                if fwd_dist < 0.045:
                    if realign and recoveries >= 1:
                        self._log.info('re-climb reached top stop - squared up')
                        break
                    recoveries += 1
                    hit = self._recover_from_wall(target_yaw, recoveries, reason='wall stall')
                    climb_start_t = time.time()
                    yaw_bad_since = None
                    check_t = climb_start_t
                    check_x = self._x
                    check_y = self._y
                    if hit:
                        break
                    continue
                check_t = now
                check_x = self._x
                check_y = self._y

        self._pub.publish(Twist())

    def _turn_to(self, yaw, tol=0.05, timeout=6.0):
        """Turn in place to odom heading `yaw` (within tol rad)."""
        from geometry_msgs.msg import Twist
        end = time.time() + timeout
        while self._yaw is not None and time.time() < end:
            err = self._angle_diff(yaw, self._yaw)
            if abs(err) < tol:
                break
            msg = Twist()
            msg.angular.z = math.copysign(max(0.25, min(0.6, 2.0 * abs(err))), err)
            self._pub.publish(msg)
            self._spin_step(0.05)
        self._pub.publish(Twist())

    def run(self, back_to_start=False, yaw_offset=0.0):
        """Climb, tip, roll down REV_DISTANCE_M. With back_to_start, keep
        reversing until back where the climb started (odom), e.g. so Nav2 can
        plan from home again mid-route instead of from the ramp's edge.
        yaw_offset: turn this much (rad) first and climb along that heading,
        e.g. the error vs the ramp's real heading; 0 = climb as currently facing."""
        from geometry_msgs.msg import Twist
        self._set_servo(0)
        for _ in range(6):
            self._spin_step(0.05)

        target_yaw = (self._yaw if self._yaw is not None else 0.0) + yaw_offset
        start = (self._x, self._y) if self._x is not None else None
        self._log.info(f'climb heading: odom {math.degrees(target_yaw):.1f} deg '
                       f'(turning {math.degrees(yaw_offset):+.1f} deg first)')
        if yaw_offset:
            self._turn_to(target_yaw)
        self._climb_to_switch(target_yaw, realign=False)

        time.sleep(1.0)
        self._set_servo(110)
        time.sleep(2.0)
        self._set_servo(0)
        time.sleep(2.0)
        self._log.info('YEEHAW')

        rev_target_yaw = self._yaw if self._yaw is not None else target_yaw
        for roll_attempt in range(2):
            start_x = self._x
            start_y = self._y
            end = time.time() + 4.2
            last_reset_t = 0.0
            rev_shifts = 0
            reset_triggered = False

            while time.time() < end:
                if self._x is not None and start_x is not None:
                    dx = self._x - start_x
                    dy = self._y - start_y
                    rev_dist = -(dx * math.cos(rev_target_yaw) + dy * math.sin(rev_target_yaw))
                    if rev_dist >= REV_DISTANCE_M:
                        self._log.info(f'cleared ramp ({rev_dist:.2f} m)')
                        break

                msg = self._reverse_cmd(rev_target_yaw)
                if self._yaw is not None:
                    err = self._angle_diff(rev_target_yaw, self._yaw)
                    if abs(err) > YAW_DEADBAND_RAD:
                        if (time.time() - last_reset_t) > 1.0 and rev_shifts < 2:
                            rev_shifts += 1
                            reset_triggered = True
                            last_reset_t = time.time()
                            end = last_reset_t + 5.0
                            self._log.warn(
                                f'yaw shift ({math.degrees(err):.1f} deg) during roll-down - resetting timer to 5s'
                            )
                self._pub.publish(msg)
                self._spin_step(0.05)

            self._pub.publish(Twist())

            if not reset_triggered or self._yaw is None:
                break
            final_err = abs(self._angle_diff(rev_target_yaw, self._yaw))
            if final_err <= YAW_DEADBAND_RAD or final_err > 0.61 or roll_attempt == 1:
                if final_err > 0.61:
                    self._log.warn(
                        f'yaw off by {math.degrees(final_err):.1f} deg - stopping cleanly instead of re-climbing'
                    )
                break

            self._log.warn(
                f'yaw still off by {math.degrees(final_err):.1f} deg after 5s roll-down - re-climbing to switch to square up'
            )
            for _ in range(6):
                self._spin_step(0.05)
            self._climb_to_switch(rev_target_yaw, realign=True)
            for _ in range(10):
                self._spin_step(0.05)

        if back_to_start and start is not None:
            sx, sy = start
            end = time.time() + 8.0
            while time.time() < end:
                ahead = (self._x - sx) * math.cos(target_yaw) + (self._y - sy) * math.sin(target_yaw)
                if ahead <= 0.02:
                    break
                self._pub.publish(self._reverse_cmd(target_yaw))
                self._spin_step(0.05)
            for _ in range(3):
                self._pub.publish(Twist())
                self._spin_step(0.05)
            self._log.info('back at the start of the climb')


def main():
    """Run the ramp drop-off on its own: ros2 run philup_clean yeehaw_node"""
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist

    rclpy.init()
    node = Node('yeehaw_node')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    servo_pub = node.create_publisher(Int32, '/ramp_servo', 10)
    yeehaw = Yeehaw(pub, servo_pub, node.get_logger(), node)
    time.sleep(1.0)
    try:
        yeehaw.run()
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            pub.publish(Twist())
            time.sleep(0.02)
        GPIO.cleanup()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

