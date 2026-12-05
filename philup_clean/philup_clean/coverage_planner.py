import rclpy
from rclpy.node import Node
from PIL import Image
import numpy as np
import yaml
import json
import os
import math
from itertools import accumulate
from scipy.ndimage import binary_erosion

# Half-size of the no-sweep square around home (m).
HOME_HALF = 0.35


class CoveragePlanner(Node):
    def __init__(self):
        super().__init__('coverage_planner')

        self.declare_parameter('map_path', '')
        self.declare_parameter('output_path', '')
        self.declare_parameter('robot_width', 0.34)
        self.declare_parameter('obstacle_clearance', 0.3)
        self.declare_parameter('ramp_file', '')
        # Max straight-run length between sweeping waypoints. Larger = fewer
        # points. Only long runs get split, and only along free cells.
        self.declare_parameter('waypoint_spacing', 1.0)
        # Drop consecutive waypoints closer than this (kills degenerate
        # duplicates from short runs; raise it to merge tight turn corners).
        self.declare_parameter('min_waypoint_spacing', 0.1)
        # Skip free runs shorter than this (m): slivers along walls/zone edges
        # that just add a back-and-forth hop without cleaning anything new.
        self.declare_parameter('min_segment_length', 0.25)
        # The ramp sits straight AHEAD of the saved home pose (yeehaw drives
        # forward onto it). Its low end is invisible to the 2D lidar, so the
        # map shows it as free floor; these carve it out as a keep-out box.
        #   ramp_gap:    home centre -> near edge of the ramp, along home yaw
        #   ramp_length: how far the ramp extends forward from that edge
        #   ramp_width:  ramp width, centred on the home heading line
        self.declare_parameter('ramp_gap', 0.30)
        self.declare_parameter('ramp_length', 0.80)
        self.declare_parameter('ramp_width', 0.45)
        # Also write map_keepout.pgm/.yaml (ramp painted as a wall) next to the
        # map so Nav2 plans around the ramp too. nav.launch.py prefers it.
        self.declare_parameter('write_keepout_map', True)
        # Mid-route trips home to empty the bin. Each is inserted at a row
        # boundary near an even split of the route, preferring the row end
        # closest to home. 0 = only empty at the end.
        self.declare_parameter('interim_returns', 1)

        map_path    = self.get_parameter('map_path').get_parameter_value().string_value
        output_path = self.get_parameter('output_path').get_parameter_value().string_value
        robot_width = self.get_parameter('robot_width').get_parameter_value().double_value
        clearance   = self.get_parameter('obstacle_clearance').get_parameter_value().double_value
        ramp_file = self.get_parameter('ramp_file').get_parameter_value().string_value
        waypoint_spacing = self.get_parameter('waypoint_spacing').get_parameter_value().double_value
        min_waypoint_spacing = self.get_parameter('min_waypoint_spacing').get_parameter_value().double_value
        min_segment_length = self.get_parameter('min_segment_length').get_parameter_value().double_value
        ramp_box = tuple(self.get_parameter(k).get_parameter_value().double_value
                         for k in ('ramp_gap', 'ramp_length', 'ramp_width'))
        interim_returns = max(0, self.get_parameter('interim_returns').get_parameter_value().integer_value)
        write_keepout = self.get_parameter('write_keepout_map').get_parameter_value().bool_value
        if not ramp_file:
            raise ValueError('Set ramp_file to the saved map-frame ramp pose JSON')
        with open(os.path.expanduser(ramp_file)) as f:
            ramp = json.load(f)
        if ramp.get('frame_id') != 'map':
            raise ValueError('Ramp pose must be in the map frame')
        ramp_x, ramp_y, ramp_yaw = (float(ramp[k]) for k in ('x', 'y', 'yaw'))
        if not all(np.isfinite(v) for v in (ramp_x, ramp_y, ramp_yaw)):
            raise ValueError('Ramp pose must contain finite x, y, yaw')

        if not map_path:
            self.get_logger().error('No map_path provided')
            return

        waypoints, zones, keepout = self.generate_path(
            map_path, robot_width, clearance, ramp_x, ramp_y, ramp_yaw,
            waypoint_spacing, min_waypoint_spacing, ramp_box, interim_returns,
            min_segment_length)

        if output_path:
            out_dir = os.path.dirname(os.path.abspath(output_path))
            os.makedirs(out_dir, exist_ok=True)
            with open(output_path, 'w') as f:
                json.dump(waypoints, f, indent=2)
            self.get_logger().info(f'Saved {len(waypoints)} waypoints to {output_path}')
            # Keep-out polygons for plot_waypoints.py (drawn in red)
            zone_path = os.path.join(out_dir, 'ramp_zone.json')
            with open(zone_path, 'w') as f:
                json.dump(zones, f, indent=2)
            self.get_logger().info(f'Saved ramp keep-out zones to {zone_path}')
        else:
            self.get_logger().warn('No output_path provided')

        if write_keepout:
            self.write_keepout_map(map_path, *keepout)

    def generate_path(self, map_path, robot_width, clearance, ramp_x, ramp_y, ramp_yaw,
                      waypoint_spacing=1.0, min_waypoint_spacing=0.1,
                      ramp_box=(0.30, 0.80, 0.45), interim_returns=1,
                      min_segment_length=0.25):
        """Returns (waypoints, keep-out zones for the plot, (map data, map
        meta, ramp mask) for write_keepout_map)."""
        yaml_path = map_path.replace('.pgm', '.yaml')
        with open(yaml_path, 'r') as f:
            meta = yaml.safe_load(f)

        resolution = float(meta['resolution'])
        ox, oy, map_yaw = map(float, meta['origin'])
        if resolution <= 0 or robot_width <= 0 or clearance < 0:
            raise ValueError('Resolution and robot width must be positive; clearance nonnegative')
        if waypoint_spacing <= 0 or min_waypoint_spacing < 0:
            raise ValueError('waypoint_spacing must be positive; min_waypoint_spacing nonnegative')
        if meta.get('mode', 'trinary') != 'trinary':
            raise ValueError('This planner requires a trinary occupancy map')
        free_thresh = float(meta.get('free_thresh', 0.196))
        data = np.array(Image.open(map_path).convert('L'))
        height, width = data.shape
        occupied_probability = data / 255.0 if meta.get('negate', 0) else 1.0 - data / 255.0
        # Conventional saved-map gray must remain unknown in map_server too.
        gray_probability = 205 / 255.0 if meta.get('negate', 0) else 1.0 - 205 / 255.0
        if np.any(data == 205) and gray_probability < free_thresh:
            raise ValueError('Map threshold treats gray (205) as free. Set map.yaml free_thresh to 0.196.')
        free_mask = occupied_probability < free_thresh

        cols, rows = np.meshgrid(np.arange(width), np.arange(height))
        lx = (cols + 0.5) * resolution
        ly = (height - rows - 0.5) * resolution
        wx = ox + math.cos(map_yaw)*lx - math.sin(map_yaw)*ly
        wy = oy + math.sin(map_yaw)*lx + math.cos(map_yaw)*ly

        # Ramp keep-out: a box in front of home, in home's own frame
        # (u = forward along ramp_yaw, v = to the left).
        cy, sy_ = math.cos(ramp_yaw), math.sin(ramp_yaw)
        u = (wx - ramp_x) * cy + (wy - ramp_y) * sy_
        v = -(wx - ramp_x) * sy_ + (wy - ramp_y) * cy
        g, L, W = ramp_box
        ramp_rect = (u >= g) & (u <= g + L) & (np.abs(v) <= W / 2.0)
        # Treat the ramp as an obstacle BEFORE erosion, so the usual clearance
        # is kept from it just like from a wall.
        free_mask = free_mask & ~ramp_rect

        def to_world(pu, pv):
            return [ramp_x + pu * cy - pv * sy_, ramp_y + pu * sy_ + pv * cy]
        h = HOME_HALF
        zones = {
            'ramp': [to_world(g, -W / 2), to_world(g + L, -W / 2),
                     to_world(g + L, W / 2), to_world(g, W / 2)],
            'home': [[ramp_x + dx, ramp_y + dy] for dx, dy in ((-h, -h), (h, -h), (h, h), (-h, h))],
        }

        # Preserve clearance as a CENTER-to-obstacle distance, with a radius minimum.
        center_clearance = max(clearance, robot_width / 2.0)
        if clearance < robot_width / 2.0:
            self.get_logger().warn('Clearance below robot radius; using robot_width / 2 instead')
        cells = max(1, math.ceil(center_clearance / resolution))
        # Disk structuring element gives radial (Euclidean) clearance. A square
        # over-erodes diagonally by sqrt(2), which bites hardest on angled walls.
        yy, xx = np.ogrid[-cells:cells + 1, -cells:cells + 1]
        disk = xx**2 + yy**2 <= cells**2
        safe_mask = binary_erosion(free_mask, structure=disk, border_value=0)
        # Exit point: the robot faces the ramp at home, so leave sideways
        # (or backwards) to the nearest safe spot instead of driving ahead.
        exit_pt = self.find_exit(safe_mask, wx, wy, u, v)
        safe_mask[(abs(wx-ramp_x) <= HOME_HALF) & (abs(wy-ramp_y) <= HOME_HALF)] = False

        # Align the sweep to the room's long axis (principal axis of the free
        # space) instead of the image grid, so rows run parallel to the walls.
        sy, sx = np.nonzero(safe_mask)
        if not len(sx):
            raise ValueError('No free cells remain after applying clearance')
        pts = np.column_stack([sx, sy]).astype(float)
        centroid = pts.mean(0)
        _, _, vt = np.linalg.svd(pts - centroid, full_matrices=False)
        d_col, d_row = vt[0]            # dominant axis, image coords (col, row)
        n_col, n_row = -d_row, d_col    # perpendicular, sets the sweep spacing
        rel = pts - centroid
        t_proj = rel[:, 0]*d_col + rel[:, 1]*d_row   # along the sweep axis
        s_proj = rel[:, 0]*n_col + rel[:, 1]*n_row   # across it (row to row)
        t_min, t_max = float(t_proj.min()), float(t_proj.max())
        s_min, s_max = float(s_proj.min()), float(s_proj.max())
        row_step = max(1, int(robot_width / resolution))
        # Heading along the dominant axis, taken back into the world frame
        # (image row increases downward, hence -d_row).
        heading_axis = map_yaw + math.atan2(-d_row, d_col)
        seg_spacing_cells = max(1.0, waypoint_spacing / resolution)

        home = dict(x=ramp_x, y=ramp_y, yaw=ramp_yaw, action='none')
        dropoff = dict(x=ramp_x, y=ramp_y, yaw=ramp_yaw, action='dropoff')
        leave, approach = [], []
        if exit_pt is not None:
            ex, ey = exit_pt
            # leave home sideways via the exit point; come back the same way
            leave = [dict(x=ex, y=ey, yaw=math.atan2(ey - ramp_y, ex - ramp_x), action='none')]
            approach = [dict(leave[0], yaw=math.atan2(ramp_y - ey, ramp_x - ex))]

        # Start the sweep at the corner nearest home: the row side (s) and the
        # row end (t) closest to it, so the first leg doesn't open with a
        # long diagonal across the room.
        hdx, hdy = ramp_x - ox, ramp_y - oy
        h_col = (math.cos(map_yaw)*hdx + math.sin(map_yaw)*hdy) / resolution - 0.5
        h_row = height - (-math.sin(map_yaw)*hdx + math.cos(map_yaw)*hdy) / resolution - 0.5
        h_t = (h_col - centroid[0])*d_col + (h_row - centroid[1])*d_row
        h_s = (h_col - centroid[0])*n_col + (h_row - centroid[1])*n_row
        s_values = np.arange(s_min, s_max + 1e-9, row_step)
        if abs(h_s - s_max) < abs(h_s - s_min):
            s_values = s_values[::-1]
        forward = abs(h_t - t_min) <= abs(h_t - t_max)
        min_seg_cells = min_segment_length / resolution

        rows_wps = []   # sweep waypoints, one list per row
        row_count = 0
        for s in s_values:
            ts = np.arange(t_min, t_max + 1.0)
            scols = np.rint(centroid[0] + ts*d_col + s*n_col).astype(int)
            srows = np.rint(centroid[1] + ts*d_row + s*n_row).astype(int)
            valid = (scols >= 0) & (scols < width) & (srows >= 0) & (srows < height)
            free = np.zeros(len(ts), dtype=bool)
            free[valid] = safe_mask[srows[valid], scols[valid]]
            idx = np.flatnonzero(free)
            # Keep separate free runs separate instead of sweeping through gaps.
            segments = [g for g in np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
                        if len(g) and g[-1] - g[0] >= min_seg_cells]
            if segments:
                row = []
                if not forward:
                    segments = segments[::-1]
                heading = heading_axis + (0.0 if forward else math.pi)
                heading = math.atan2(math.sin(heading), math.cos(heading))
                for segment in segments:
                    a, b = (segment[0], segment[-1]) if forward else (segment[-1], segment[0])
                    # a..b are contiguous free samples (no gaps), so every
                    # interpolated point here lands in safe_mask. Only long runs
                    # get split; transits between runs get no intermediates.
                    n_int = max(1, int(math.ceil(abs(b - a) / seg_spacing_cells)))
                    for j, kf in enumerate(np.linspace(a, b, n_int + 1)):
                        k = int(round(kf))
                        r, c = int(srows[k]), int(scols[k])
                        action = 'none' if j == 0 else 'sweeping'
                        row.append(dict(x=float(wx[r, c]), y=float(wy[r, c]),
                                        yaw=heading, action=action))
                rows_wps.append(row)
                forward = not forward
                row_count += 1
        if not row_count:
            raise ValueError('No sweep rows remain after applying clearance')

        # Drop consecutive waypoints closer than min_waypoint_spacing.
        prev = (leave or [home])[-1]
        for row in rows_wps:
            kept = []
            for wp in row:
                if math.hypot(wp['x'] - prev['x'], wp['y'] - prev['y']) >= min_waypoint_spacing:
                    kept.append(wp)
                    prev = wp
            row[:] = kept
        rows_wps = [row for row in rows_wps if row]

        breaks = self.pick_returns(rows_wps, (leave or [home])[-1], ramp_x, ramp_y,
                                   interim_returns)
        trip = approach + [dropoff] + leave   # home to empty, then back out
        out = [home] + leave
        for k, row in enumerate(rows_wps):
            out += row
            if k in breaks:
                out += trip
        out += approach + [dropoff]
        self.get_logger().info(
            f'Generated {len(out)} waypoints across {row_count} rows, '
            f'{len(breaks)} mid-route drop-off(s)'
            + (f' after row(s) {", ".join(str(b + 1) for b in sorted(breaks))}' if breaks else ''))
        return out, zones, (data, meta, ramp_rect)

    def pick_returns(self, rows_wps, start, hx, hy, n):
        """Row indices after which to go home and empty (mid-route), splitting
        the route evenly by distance driven (metres), not waypoint count."""
        nrows = len(rows_wps)
        if n <= 0 or nrows < 2:
            if n > 0:
                self.get_logger().warn('Too few rows for a mid-route drop-off; skipping')
            return set()
        lengths, prev = [], start
        for row in rows_wps:   # each row's length includes the hop into it
            d = 0.0
            for wp in row:
                d += math.hypot(wp['x'] - prev['x'], wp['y'] - prev['y'])
                prev = wp
            lengths.append(d)
        cum = list(accumulate(lengths))
        total = cum[-1]
        chosen = set()
        for i in range(1, n + 1):
            target = total * i / (n + 1)
            cands = [k for k in range(nrows - 1) if k not in chosen]
            if not cands:
                break
            mid = min(cands, key=lambda k: abs(cum[k] - target))
            # among boundaries within 20% of the route of the even split,
            # take the row end nearest home
            near = [k for k in cands if abs(cum[k] - target) <= 0.2 * total] or [mid]
            best = min(near, key=lambda k: math.hypot(rows_wps[k][-1]['x'] - hx,
                                                       rows_wps[k][-1]['y'] - hy))
            chosen.add(best)
        return chosen

    def find_exit(self, safe_mask, wx, wy, u, v):
        """Nearest safe cell beside (or behind) home, never ahead of it."""
        dist = np.hypot(u, v)
        # beside: within +-45 deg of straight left/right; behind as a fallback
        beside = (np.abs(u) <= np.abs(v)) & (dist >= 0.3) & (dist <= 1.0) & safe_mask
        behind = (u < 0) & (dist >= 0.3) & (dist <= 1.0) & safe_mask
        for cand, label in ((beside, 'beside'), (behind, 'behind')):
            if cand.any():
                d = np.where(cand, dist, np.inf)
                r, c = np.unravel_index(np.argmin(d), d.shape)
                self.get_logger().info(
                    f'Exit waypoint {label} home at {float(dist[r, c]):.2f} m')
                return float(wx[r, c]), float(wy[r, c])
        self.get_logger().warn('No safe exit point beside/behind home; '
                               'robot will leave home however Nav2 chooses')
        return None

    def write_keepout_map(self, map_path, data, meta, ramp_rect):
        """map_keepout.pgm/.yaml: the SLAM map with the ramp painted as a wall."""
        out = data.copy()
        out[ramp_rect] = 255 if meta.get('negate', 0) else 0   # occupied
        base = os.path.join(os.path.dirname(os.path.abspath(map_path)), 'map_keepout')
        Image.fromarray(out).save(base + '.pgm')
        meta = dict(meta, image='map_keepout.pgm')
        with open(base + '.yaml', 'w') as f:
            yaml.safe_dump(meta, f, default_flow_style=None)
        self.get_logger().info(f'Saved Nav2 keep-out map to {base}.yaml')


def main(args=None):
    rclpy.init(args=args)
    node = CoveragePlanner()
    node.destroy_node()
    rclpy.shutdown()
