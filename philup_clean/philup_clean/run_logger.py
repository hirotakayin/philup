"""Debug logging for waypoint_adapter: a start line and summary per waypoint
(overshoot, degrees turned, spinning in place -> SPIN), JUMP warnings when the
pose moves faster than commanded (odom vs AMCL), and a 10 Hz CSV in
~/philup_logs for tools/plot_waypoints.py --track.
"""
import csv
import math
import os
import queue
import threading
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from std_msgs.msg import Float32MultiArray
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

SAMPLE_DT = 0.1
SPIN_WARN_DEG = 300.0     # more than this at one waypoint counts as a spin
SPIN_W = 0.3              # rad/s: turning ...
SPIN_V = 0.02             # m/s:   ... while (almost) not moving = in place
JUMP_DEG = 10.0           # heading change per sample beyond what was commanded
JUMP_M = 0.15             # position change per sample beyond what was commanded


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class RunLogger:
    def __init__(self, node, log_dir='~/philup_logs'):
        self._node = node
        self._log = node.get_logger()
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, node)
        self._cmd = (0.0, 0.0)
        node.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self._amcl_std = ('', '')   # AMCL's own 1-sigma: position (m), heading (deg)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10)
        self._wheel = [''] * 7      # driver's /wheel_debug, latest
        node.create_subscription(Float32MultiArray, '/wheel_debug',
                                 lambda m: setattr(self, '_wheel', [f'{v:.3f}' for v in m.data]), 10)
        self._prev = None           # (map pose, odom pose) at the last sample

        log_dir = os.path.expanduser(log_dir)
        os.makedirs(log_dir, exist_ok=True)
        self.path = os.path.join(log_dir, time.strftime('run_%Y%m%d_%H%M%S.csv'))
        # Rows go to the SD card from a background thread: a write that hits
        # the kernel's 5 s writeback can block for seconds on a slow card, and
        # this node's thread also runs yeehaw's control loop.
        self._rows = queue.SimpleQueue()
        self._writer = threading.Thread(target=self._write_rows, daemon=True)
        self._writer.start()
        self._rows.put(['t', 'label', 'tx', 'ty', 'tyaw', 'x', 'y', 'yaw', 'v_cmd', 'w_cmd',
                            'odom_x', 'odom_y', 'odom_yaw', 'amcl_xy_std', 'amcl_yaw_std_deg',
                            'tgt_l', 'tgt_r', 'meas_l', 'meas_r', 'pwm_l', 'pwm_r', 'drv_dt'])
        self._t0 = time.monotonic()
        self._cur = None
        node.create_timer(SAMPLE_DT, self._sample)
        self._log.info(f'Logging run to {self.path}')

    def _on_cmd(self, msg):
        self._cmd = (msg.linear.x, msg.angular.z)

    def _on_amcl(self, msg):
        c = msg.pose.covariance
        self._amcl_std = (f'{math.sqrt(max(c[0], c[7], 0.0)):.3f}',
                          f'{math.degrees(math.sqrt(max(c[35], 0.0))):.1f}')

    def pose(self, frame='map'):
        """Robot (x, y, yaw) in `frame` (map = AMCL, odom = driver), or None."""
        try:
            t = self._tf.lookup_transform(frame, 'base_link', Time())
        except TransformException:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, _yaw(tr.rotation)

    def heading_check(self, label, wp, warn_deg=5.0):
        """Log how far the robot's map pose is from wp (e.g. home before a
        climb). Returns the heading error in rad (+ = left), or None."""
        p = self.pose()
        if p is None:
            self._log.warn(f'{label}: no map pose to check against')
            return None
        dyaw = math.degrees(_wrap(p[2] - wp.get('yaw', 0.0)))
        dist = 100 * math.hypot(p[0] - wp['x'], p[1] - wp['y'])
        msg = (f'{label}: heading {math.degrees(p[2]):.1f} deg vs saved {math.degrees(wp.get("yaw", 0.0)):.1f} '
               f'-> off by {dyaw:+.1f} deg (+ = left), {dist:.0f} cm from the saved spot '
               f'(AMCL std {self._amcl_std[0] or "n/a"} m, {self._amcl_std[1] or "n/a"} deg)')
        (self._log.warn if abs(dyaw) > warn_deg else self._log.info)(msg)
        return math.radians(dyaw)

    def begin(self, label, wp):
        """Start tracking a new target (ends the previous one)."""
        self.end()
        p = self.pose()
        self._cur = dict(label=label, wp=wp, t=time.monotonic(), last=p,
                         path=0.0, turn=0.0, spin_t=0.0, max_v=0.0, max_w=0.0,
                         straight=math.hypot(wp['x'] - p[0], wp['y'] - p[1]) if p else float('nan'))
        msg = (f'{label} -> ({wp["x"]:.2f}, {wp["y"]:.2f}) yaw {math.degrees(wp.get("yaw", 0.0)):.0f} deg '
               f'[{wp.get("action", "none")}]')
        if p:
            face = math.atan2(wp['y'] - p[1], wp['x'] - p[0])
            msg += (f' | from ({p[0]:.2f}, {p[1]:.2f}) yaw {math.degrees(p[2]):.0f}: '
                    f'{self._cur["straight"]:.2f} m away, '
                    f'turn {math.degrees(_wrap(face - p[2])):.0f} deg to face it, '
                    f'final heading change {math.degrees(_wrap(wp.get("yaw", 0.0) - p[2])):.0f} deg')
        self._log.info(msg)

    def end(self):
        """Log the summary for the current target, if any."""
        c, self._cur = self._cur, None
        if c is None:
            return
        wp, p = c['wp'], self.pose()
        msg = f'{c["label"]} done in {time.monotonic() - c["t"]:.1f}s'
        if p:
            msg += (f' | off target {100 * math.hypot(wp["x"] - p[0], wp["y"] - p[1]):.0f} cm, '
                    f'{abs(math.degrees(_wrap(wp.get("yaw", 0.0) - p[2]))):.0f} deg')
        msg += (f' | drove {c["path"]:.2f} m (straight {c["straight"]:.2f} m)'
                f' | turned {math.degrees(c["turn"]):.0f} deg total, {c["spin_t"]:.1f}s spinning in place'
                f' | max v {c["max_v"]:.2f} m/s, max w {c["max_w"]:.2f} rad/s')
        if math.degrees(c['turn']) > SPIN_WARN_DEG:
            self._log.warn('SPIN ' + msg)
        else:
            self._log.info(msg)

    def _sample(self):
        p, o, c = self.pose(), self.pose('odom'), self._cur
        v, w = self._cmd
        wp, label = (c['wp'], c['label']) if c else ({}, '')

        def cols(q):
            return [f'{a:.3f}' for a in q] if q else ['', '', '']
        self._rows.put([f'{time.monotonic() - self._t0:.2f}', label,
                            wp.get('x', ''), wp.get('y', ''), wp.get('yaw', ''),
                            *cols(p), f'{v:.3f}', f'{w:.3f}', *cols(o), *self._amcl_std, *self._wheel])
        self._check_jump(p, o, v, w, label or '-')
        if c is None or p is None:
            return
        if c['last'] is not None:
            c['path'] += math.hypot(p[0] - c['last'][0], p[1] - c['last'][1])
            c['turn'] += abs(_wrap(p[2] - c['last'][2]))
        c['last'] = p
        if abs(w) > SPIN_W and abs(v) < SPIN_V:
            c['spin_t'] += SAMPLE_DT
        c['max_v'] = max(c['max_v'], abs(v))
        c['max_w'] = max(c['max_w'], abs(w))

    def _check_jump(self, p, o, v, w, label):
        prev, self._prev = self._prev, (p, o)
        if prev is None or None in (p, o, prev[0], prev[1]):
            return
        # beyond what the command could explain in one sample (with margin)
        slack_yaw = math.degrees(abs(w) * SAMPLE_DT) + JUMP_DEG
        slack_d = abs(v) * SAMPLE_DT + JUMP_M
        d_map_yaw = math.degrees(_wrap(p[2] - prev[0][2]))
        d_odom_yaw = math.degrees(_wrap(o[2] - prev[1][2]))
        d_map = math.hypot(p[0] - prev[0][0], p[1] - prev[0][1])
        d_odom = math.hypot(o[0] - prev[1][0], o[1] - prev[1][1])
        if abs(d_map_yaw) > slack_yaw or abs(d_odom_yaw) > slack_yaw:
            src = ('ODOM (gyro/driver)' if abs(d_odom_yaw) > slack_yaw
                   else 'AMCL correction (odom steady)')
            self._log.warn(f'JUMP heading at {label}: map {d_map_yaw:+.1f} deg, odom {d_odom_yaw:+.1f} deg '
                           f'in {SAMPLE_DT}s (cmd w {w:.2f}) -> {src}')
        if d_map > slack_d or d_odom > slack_d:
            src = 'ODOM (wheel slip?)' if d_odom > slack_d else 'AMCL correction (odom steady)'
            self._log.warn(f'JUMP position at {label}: map {d_map:.2f} m, odom {d_odom:.2f} m '
                           f'in {SAMPLE_DT}s (cmd v {v:.2f}) -> {src}')

    def _write_rows(self):
        with open(self.path, 'w', newline='') as f:
            out = csv.writer(f)
            while (row := self._rows.get()) is not None:
                out.writerow(row)
                f.flush()   # keep the log even if the run is killed with Ctrl+C

    def close(self):
        self.end()
        self._rows.put(None)
        self._writer.join(timeout=5.0)
        self._log.info(f'Run log saved: {self.path}')
