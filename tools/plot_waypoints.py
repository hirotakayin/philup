#!/usr/bin/env python3
"""Draw coverage waypoints on a ROS map. Standard library only (no matplotlib).

usage: python plot_waypoints.py --map map.yaml --waypoints waypoints.json
                                [--ramp ramp_pose.json] [--output waypoints_plot.png] [--scale 8]
Legend: green = start, red = end, route lines = blue for the first leg, then
        green/orange/purple after each mid-route drop-off, orange dots = sweeping,
        purple = dropoff, cyan arrow = ramp pose,
        red box = ramp keep-out (treated as a wall),
        red outline = no-sweep square around home,
        thin magenta line = where the robot actually drove (--track run CSV
        from ~/philup_logs on the robot).
"""
import argparse, csv, json, math, os, struct, zlib


def read_yaml(path):
    d = {}
    for line in open(path):
        if ':' in line:
            k, v = line.split(':', 1)
            d[k.strip()] = v.strip()
    origin = [float(t) for t in d['origin'].strip('[]').split(',')]
    return d['image'], float(d['resolution']), origin


def read_pgm(path):
    data = open(path, 'rb').read()
    toks, i = [], 0
    while len(toks) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        toks.append(data[i:j])
        i = j
    assert toks[0] == b'P5', 'expected binary PGM (P5)'
    w, h = int(toks[1]), int(toks[2])
    return w, h, data[i + 1:i + 1 + w * h]


def write_png(path, w, h, rgb):
    raw = b''.join(b'\x00' + bytes(rgb[y * w * 3:(y + 1) * w * 3]) for y in range(h))

    def chunk(t, d):
        return struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)
    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    ap.add_argument('--waypoints', required=True)
    ap.add_argument('--ramp')
    ap.add_argument('--zone', help='ramp_zone.json from the planner '
                    '(default: next to the waypoints file, if present)')
    ap.add_argument('--track', help='run_*.csv from ~/philup_logs: draw the path actually driven')
    ap.add_argument('--output', default='waypoints_plot.png')
    ap.add_argument('--scale', type=int, default=8)
    a = ap.parse_args()

    img, res, (ox, oy, _) = read_yaml(a.map)
    w, h, pix = read_pgm(os.path.join(os.path.dirname(os.path.abspath(a.map)), img))
    s = a.scale
    W, H = w * s, h * s
    # wall / free / unknown, each map cell blown up to s x s pixels
    cell = [bytes((40, 40, 40) if v < 100 else (255, 255, 255) if v > 250
                  else (190, 190, 190)) * s for v in range(256)]
    rgb = bytearray()
    for y in range(h):
        row = b''.join(cell[v] for v in pix[y * w:(y + 1) * w])
        rgb += row * s

    def to_px(mx, my):
        return (mx - ox) / res * s, (h - (my - oy) / res) * s

    def dot(px, py, r, c):
        c = bytes(c)
        for yy in range(int(py - r), int(py + r) + 1):
            for xx in range(int(px - r), int(px + r) + 1):
                if 0 <= xx < W and 0 <= yy < H and (xx - px) ** 2 + (yy - py) ** 2 <= r * r:
                    rgb[(yy * W + xx) * 3:(yy * W + xx) * 3 + 3] = c

    def line(p, q, c, r=1.2):
        n = int(max(abs(q[0] - p[0]), abs(q[1] - p[1]))) + 1
        for k in range(n + 1):
            t = k / n
            dot(p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t, r, c)

    def inside(poly, x, y):  # point in convex polygon
        sign = 0
        for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
            c = (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1)
            if c:
                if sign and (c > 0) != (sign > 0):
                    return False
                sign = c
        return True

    def zone(poly_world, fill):
        poly = [to_px(*p) for p in poly_world]
        xs, ys = [p[0] for p in poly], [p[1] for p in poly]
        for yy in range(max(0, int(min(ys))), min(H, int(max(ys)) + 1)):
            for xx in range(max(0, int(min(xs))), min(W, int(max(xs)) + 1)):
                if inside(poly, xx + 0.5, yy + 0.5):
                    o = (yy * W + xx) * 3
                    if fill:  # 50% red tint
                        rgb[o] = (rgb[o] + 230) // 2
                        rgb[o + 1] = rgb[o + 1] // 2
                        rgb[o + 2] = rgb[o + 2] // 2
        for p, q in zip(poly, poly[1:] + poly[:1]):
            line(p, q, (200, 0, 0), 1.0 if fill else 0.6)

    zone_path = a.zone or os.path.join(os.path.dirname(os.path.abspath(a.waypoints)),
                                       'ramp_zone.json')
    if os.path.exists(zone_path):
        zones = json.load(open(zone_path))
        # home: outline (no sweep points); ramp: filled (treated as a wall)
        for name, fill in (('home', False), ('ramp', True)):
            if name in zones:
                zone(zones[name], fill)
    elif a.zone:
        print(f'zone file not found: {a.zone}')

    wps = json.load(open(a.waypoints))
    pts = [to_px(p['x'], p['y']) for p in wps]
    # one colour per leg (a leg ends at each drop-off = trip home to empty)
    leg_cols = [(40, 90, 220), (0, 150, 70), (200, 110, 0), (150, 50, 200)]
    legs = [0]   # waypoints per leg
    for (p, q), wp in zip(zip(pts, pts[1:]), wps):
        line(p, q, leg_cols[(len(legs) - 1) % len(leg_cols)])
        if wp.get('action') == 'dropoff':
            legs.append(0)
        else:
            legs[-1] += 1
    for p, wp in zip(pts, wps):
        col = {'sweeping': (240, 140, 0), 'dropoff': (150, 50, 200)}.get(wp.get('action'), (40, 90, 220))
        dot(*p, s * 0.35, col)
    if pts:
        dot(*pts[0], s * 0.7, (0, 170, 0))
        dot(*pts[-1], s * 0.5, (220, 0, 0))
    if a.ramp and os.path.exists(a.ramp):
        r = json.load(open(a.ramp))
        p = to_px(r['x'], r['y'])
        L = 0.3 / res * s
        q = (p[0] + L * math.cos(r['yaw']), p[1] - L * math.sin(r['yaw']))
        line(p, q, (0, 190, 210), 2)
        dot(*p, s * 0.6, (0, 190, 210))

    if a.track:
        track = [to_px(float(r['x']), float(r['y']))
                 for r in csv.DictReader(open(a.track)) if r['x']]
        for p, q in zip(track, track[1:]):
            line(p, q, (220, 0, 180), 0.6)
        if track:
            dot(*track[-1], s * 0.6, (220, 0, 180))   # latest position
        print(f'track: {len(track)} samples from {a.track}')

    write_png(a.output, W, H, rgb)
    print(f'{len(wps)} waypoints -> {a.output} ({W}x{H})')
    print(f'{len(legs)} drop-off(s); waypoints per leg: {legs}  '
          '(leg colours: blue, green, orange, purple)')


if __name__ == '__main__':
    main()
