"""Per-waypoint debug logging for waypoint_adapter.

Console: one line when each waypoint starts and one summary when it ends:
time taken, how far off the target it finished, distance driven vs straight
line (overshoot / detours), total degrees turned and time spent spinning in
place (aggressive 360s), and the peak commanded speeds. Waypoints that turned
more than SPIN_WARN_DEG are logged as warnings tagged SPIN.

CSV (~/philup_logs/run_<date>_<time>.csv): 10 Hz samples of the target, the
robot's map pose and the /cmd_vel command, for plotting with
tools/plot_waypoints.py --track.
"""
import csv
import math
import os
import time

from geometry_msgs.msg import Twist
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

SAMPLE_DT = 0.1
SPIN_WARN_DEG = 300.0     # more than this at one waypoint counts as a spin
SPIN_W = 0.3              # rad/s: turning ...
SPIN_V = 0.02             # m/s:   ... while (almost) not moving = in place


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

        log_dir = os.path.expanduser(log_dir)
        os.makedirs(log_dir, exist_ok=True)
        self.path = os.path.join(log_dir, time.strftime('run_%Y%m%d_%H%M%S.csv'))
        self._file = open(self.path, 'w', newline='')
        self._csv = csv.writer(self._file)
        self._csv.writerow(['t', 'label', 'tx', 'ty', 'tyaw', 'x', 'y', 'yaw', 'v_cmd', 'w_cmd'])
        self._t0 = time.monotonic()
        self._cur = None
        node.create_timer(SAMPLE_DT, self._sample)
        self._log.info(f'Logging run to {self.path}')

    def _on_cmd(self, msg):
        self._cmd = (msg.linear.x, msg.angular.z)

    def pose(self):
        """Robot (x, y, yaw) in the map frame, or None if not available."""
        try:
            t = self._tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, _yaw(tr.rotation)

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
        p, c = self.pose(), self._cur
        v, w = self._cmd
        wp = c['wp'] if c else {}
        pose_cols = [f'{a:.3f}' for a in p] if p else ['', '', '']
        self._csv.writerow([f'{time.monotonic() - self._t0:.2f}', c['label'] if c else '',
                            wp.get('x', ''), wp.get('y', ''), wp.get('yaw', ''),
                            *pose_cols, f'{v:.3f}', f'{w:.3f}'])
        self._file.flush()   # keep the log even if the run is killed with Ctrl+C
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

    def close(self):
        self.end()
        self._file.close()
        self._log.info(f'Run log saved: {self.path}')
