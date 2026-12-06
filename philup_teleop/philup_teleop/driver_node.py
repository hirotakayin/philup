#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from std_msgs.msg import Float32MultiArray, Int32
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from Rosmaster_Lib import Rosmaster
import math
import time

GYRO_SIGN = -1.0
LINEAR_SCALE = 0.74
GYRO_DEADBAND = 0.005
MAX_DT = 0.1
WHEEL_SEP = 0.209
TICKS_PER_METER = 25800.0
KP = 90.0
KI = 220.0
MAX_INTEGRAL = 0.45

class YahboomDriver(Node):
    def __init__(self):
        super().__init__('yahboom_driver')
        self.car = Rosmaster(car_type=4, com="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0")
        self.car.create_receive_threading()
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.servo_sub = self.create_subscription(Int32, '/ramp_servo', self.servo_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        # [target L, target R, measured L, measured R (m/s), pwm L, pwm R, loop dt (s)]
        self.wheel_pub = self.create_publisher(Float32MultiArray, '/wheel_debug', 10)
        self.br = TransformBroadcaster(self)

        self.target_left = 0.0
        self.target_right = 0.0
        self.int_left = 0.0
        self.int_right = 0.0
        self.last_m1, self.last_m2, _, _ = self.car.get_motor_encoder()

        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        time.sleep(0.5)   # let the receive thread get a first attitude report
        self.yaw0 = self.car.get_imu_attitude_data()[2]   # odom starts at heading 0
        self.last_time = self.get_clock().now()
        self.last_cmd_time = self.last_time
        self.create_timer(0.05, self.control_and_odom_loop)
        self.get_logger().info('Yahboom encoder PI driver ready')

    def servo_cb(self, msg):
        angle = max(0, min(180, int(msg.data)))
        self.car.set_pwm_servo(1, angle)

    def cmd_vel_cb(self, msg):
        vx = msg.linear.x
        self.last_cmd_time = self.get_clock().now()
        az = msg.angular.z
        self.target_left = vx - az * WHEEL_SEP / 2.0
        self.target_right = vx + az * WHEEL_SEP / 2.0
        if abs(self.target_left) < 1e-3:
            self.int_left = 0.0
        if abs(self.target_right) < 1e-3:
            self.int_right = 0.0

    def _compute_pwm(self, target_v, measured_v, integral, dt):
        if abs(target_v) < 1e-3:
            return 0, 0.0
        err = target_v - measured_v
        integral = max(-MAX_INTEGRAL, min(MAX_INTEGRAL, integral + err * dt))
        pwm = KP * err + KI * integral
        return max(-100, min(100, int(round(pwm)))), integral

    def control_and_odom_loop(self):
        now = self.get_clock().now()
        raw_dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        dt = max(1e-3, min(raw_dt, MAX_DT))

        try:
            m1, m2, _, _ = self.car.get_motor_encoder()
            dm1 = m1 - self.last_m1
            dm2 = -(m2 - self.last_m2)  # Motor 2 wired inverted
            self.last_m1, self.last_m2 = m1, m2
            meas_right = (dm1 / TICKS_PER_METER) / dt
            meas_left = (dm2 / TICKS_PER_METER) / dt
        except Exception:
            meas_right = self.target_right
            meas_left = self.target_left

        if (now - self.last_cmd_time).nanoseconds / 1e9 > 0.35:
            self.target_left = 0.0
            self.target_right = 0.0
            self.int_left = 0.0
            self.int_right = 0.0

        pwm_left, self.int_left = self._compute_pwm(self.target_left, meas_left, self.int_left, dt)
        pwm_right, self.int_right = self._compute_pwm(self.target_right, meas_right, self.int_right, dt)
        self.car.set_motor(pwm_right, -pwm_left, 0, 0)
        self.wheel_pub.publish(Float32MultiArray(data=[
            float(v) for v in (self.target_left, self.target_right, meas_left, meas_right,
                               pwm_left, pwm_right, raw_dt)]))

        try:
            _, vy, _ = self.car.get_motion_data()
            vx = -vy * LINEAR_SCALE
            _, _, gz = self.car.get_gyroscope_data()
            gz *= GYRO_SIGN
            if abs(gz) < GYRO_DEADBAND:
                gz = 0.0
            # heading from the board's fused yaw: integrating gz ourselves
            # over-counted slow turns by up to ~6%. Left (CCW) = up, as before.
            self.th = math.radians(self.car.get_imu_attitude_data()[2] - self.yaw0)
        except Exception:
            vx = 0.0
            gz = 0.0

        self.x += vx * math.cos(self.th) * dt
        self.y += vx * math.sin(self.th) * dt
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = math.sin(self.th / 2)
        t.transform.rotation.w = math.cos(self.th / 2)
        self.br.sendTransform(t)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.th / 2)
        odom.pose.pose.orientation.w = math.cos(self.th / 2)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = gz
        odom.pose.covariance[0] = 0.1
        odom.pose.covariance[7] = 0.1
        odom.pose.covariance[35] = 0.2
        odom.twist.covariance[0] = 0.1
        odom.twist.covariance[35] = 0.2
        self.odom_pub.publish(odom)

    def destroy_node(self):
        self.car.set_motor(0, 0, 0, 0)
        super().destroy_node()

def main():
    rclpy.init()
    node = YahboomDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
