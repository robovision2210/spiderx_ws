#!/usr/bin/env python3
"""Score a SpiderX M7/M8/M9 simulation run recorded by scripts/m7/m7_run.py (SIMULATION ONLY).

Every estimate is compared with Gazebo ground truth (the simulator's dummy_link pose, which no
estimator ever receives), as the pose of base_footprint:

  leg odometry  /spiderx/leg_odometry (odom -> dummy_link)            M7
  EKF           /odometry/filtered    (odom -> dummy_link)            M7
  SLAM / AMCL   TF map -> base_footprint                              M8 (SLAM), M9 (AMCL)

Drift: each estimate is aligned to ground truth once, at the arm time (a rigid 2D transform), and
its later error is the difference from ground truth. Per cycle: the ground-truth body motion of
each completed gait cycle (from the locomotion status), in the body frame at the cycle's start.
Map (M8): every occupied cell of the saved map, put in the world by the SLAM alignment, against
the walls and obstacles of spiderx_fortress.sdf (their surfaces). Goals (M9): ground truth at each
result against the goal, put in the world by the M8 map alignment (--map-alignment) when given.

Usage: score_m7.py RUN_DRIVER_DIR [--map-alignment M8_SCORE.json] [--map-dir DIR]
                   [--png map.png] [--out score.json]
"""
import argparse
import bisect
import json
import math
import os
import sys

FP_IN_BODY = (0.051152, -0.051836, math.pi / 2)    # base_footprint in dummy_link (= base_link)
MATCH_S = 0.1                                      # ground truth within this of a sample (sim)
# spiderx_fortress.sdf (static): rectangles (cx, cy, yaw, sx, sy) and circles (cx, cy, r)
WORLD_RECTS = ((0.0, 3.05, 0.0, 6.2, 0.1), (0.0, -3.05, 0.0, 6.2, 0.1),
               (3.05, 0.0, 0.0, 0.1, 6.0), (-3.05, 0.0, 0.0, 0.1, 6.0),
               (1.5, 1.0, 0.4, 0.5, 0.5), (-1.2, -1.6, 0.0, 0.8, 0.4))
WORLD_CIRCLES = ((-1.0, 1.4, 0.2),)


# ======================================================================= 2D poses (x, y, yaw)
def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def relative(a, b):
    """b in the frame of a."""
    return compose(inverse(a), b)


# ======================================================================= loading
def load_jsonl(path):
    """The records of a .jsonl file, or of its .jsonl.gz (the committed evidence) if absent."""
    if os.path.exists(path):
        with open(path) as f:
            return [json.loads(line) for line in f if line.strip()]
    if os.path.exists(path + '.gz'):
        import gzip
        with gzip.open(path + '.gz', 'rt') as f:
            return [json.loads(line) for line in f if line.strip()]
    return []


class Track:
    """Time-sorted poses with nearest-sample lookup."""

    def __init__(self, samples):
        samples = sorted(samples)
        self.t = [s[0] for s in samples]
        self.p = [s[1] for s in samples]

    def __len__(self):
        return len(self.t)

    def near(self, t, tol=MATCH_S):
        i = bisect.bisect_left(self.t, t)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(self.t) and abs(self.t[j] - t) <= tol:
                if best is None or abs(self.t[j] - t) < abs(self.t[best] - t):
                    best = j
        return None if best is None else self.p[best]


def gt_track(rows):
    return Track([(r['t'], compose((r['x'], r['y'], r['yaw']), FP_IN_BODY)) for r in rows])


def odom_track(rows):
    return Track([(r['t'], compose((r['x'], r['y'], r['yaw']), FP_IN_BODY)) for r in rows])


def tf_track(rows, key):
    return Track([(r[key]['t'], (r[key]['x'], r[key]['y'], r[key]['yaw']))
                  for r in rows if key in r])


# ======================================================================= metrics
def alignment(gt, est, t_a):
    g, e = gt.near(t_a), est.near(t_a, tol=0.5)
    if g is None or e is None:
        return None
    return compose(g, inverse(e))                   # T_world_estimateframe


def drift(gt, est, t_a, t_end, align=None):
    align = align if align is not None else alignment(gt, est, t_a)
    if align is None:
        return {'available': False}
    errs = []
    for t, p in zip(est.t, est.p):
        if t < t_a or t > t_end:
            continue
        g = gt.near(t)
        if g is None:
            continue
        w = compose(align, p)
        errs.append((t, math.hypot(w[0] - g[0], w[1] - g[1]), wrap(w[2] - g[2])))
    if not errs:
        return {'available': False}
    t_f, pos_f, yaw_f = errs[-1]
    return {'available': True, 'samples': len(errs), 'final_t': t_f,
            'final_position_error_m': pos_f, 'final_yaw_error_rad': yaw_f,
            'max_position_error_m': max(e[1] for e in errs),
            'max_abs_yaw_error_rad': max(abs(e[2]) for e in errs),
            'alignment_world_from_frame': list(align)}


def gt_motion(gt, t_a, t_end):
    pts = [(t, p) for t, p in zip(gt.t, gt.p) if t_a <= t <= t_end]
    if len(pts) < 2:
        return None
    path = sum(math.hypot(b[1][0] - a[1][0], b[1][1] - a[1][1]) for a, b in zip(pts, pts[1:]))
    turned = sum(abs(wrap(b[1][2] - a[1][2])) for a, b in zip(pts, pts[1:]))
    net = relative(pts[0][1], pts[-1][1])
    return {'path_length_m': path, 'abs_yaw_turned_rad': turned,
            'net_displacement_m': math.hypot(net[0], net[1]), 'net_in_start_frame': list(net),
            'start': list(pts[0][1]), 'end': list(pts[-1][1]), 't_start': pts[0][0],
            't_end': pts[-1][0]}


def cycle_boundaries(status_rows):
    """(sim_s, family, delta) for each completed cycle, from the locomotion status records."""
    out, prev = [], None
    for r in status_rows:
        cur = (r.get('cycles'), r.get('turn_cycles'), r.get('arc_cycles'))
        if prev is not None and r.get('sim_s') is not None and cur != prev:
            for fam, a, b in zip(('walk', 'turn', 'arc'), prev, cur):
                if a is not None and b is not None and a != b:
                    out.append((r['sim_s'], fam, b - a))
        prev = cur
    return out


def planned_motion(status_rows, t0, t1):
    """The planned base_footprint motion between two cycle boundaries (steering runs only: the
    status then carries planned_pose, base_link in its frame at the arm)."""
    def pose(t):
        rows = [r for r in status_rows if r.get('planned_pose') is not None and
                r.get('sim_s') is not None and r['sim_s'] <= t]
        return compose(tuple(rows[-1]['planned_pose']), FP_IN_BODY) if rows else None
    a, b = pose(t0), pose(t1)
    return None if a is None or b is None else relative(a, b)


def per_cycle(gt, est_tracks, t_a, bounds, tol=0.25, status_rows=()):
    rows, t_prev = [], t_a
    for t, fam, d in bounds:
        g0, g1 = gt.near(t_prev, tol), gt.near(t, tol)
        row = {'t_start': t_prev, 't_end': t, 'family': fam, 'direction': d}
        if g0 is not None and g1 is not None:
            m = relative(g0, g1)          # in base_footprint at the start: +x forward, +y left
            row['gt'] = {'forward_m': m[0], 'left_m': m[1], 'yaw_rad': m[2]}
        p = planned_motion(status_rows, t_prev, t)
        if p is not None:
            row['planned'] = {'forward_m': p[0], 'left_m': p[1], 'yaw_rad': p[2]}
        for name, tr in est_tracks.items():
            e0, e1 = tr.near(t_prev, tol), tr.near(t, tol)
            if e0 is not None and e1 is not None:
                m = relative(e0, e1)
                row[name] = {'forward_m': m[0], 'left_m': m[1], 'yaw_rad': m[2]}
        rows.append(row)
        t_prev = t
    return rows


# ======================================================================= the map
def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    if tokens[0] != b'P5':
        raise ValueError('only binary PGM (P5) maps are read')
    w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval > 255:
        raise ValueError('16-bit PGM maps are not read')
    i += 1                                          # the single whitespace after maxval
    pix = data[i:i + w * h]
    if len(pix) != w * h:
        raise ValueError('truncated PGM')
    return w, h, pix


def read_map_yaml(path):
    import yaml
    with open(path) as f:
        return yaml.safe_load(f)


def dist_to_world(x, y):
    best = math.inf
    for cx, cy, yaw, sx, sy in WORLD_RECTS:
        c, s = math.cos(yaw), math.sin(yaw)
        lx, ly = c * (x - cx) + s * (y - cy), -s * (x - cx) + c * (y - cy)
        dx, dy = abs(lx) - sx / 2.0, abs(ly) - sy / 2.0
        if dx <= 0.0 and dy <= 0.0:
            d = min(-dx, -dy)                       # inside: to the nearest face
        else:
            d = math.hypot(max(dx, 0.0), max(dy, 0.0))
        best = min(best, d)
    for cx, cy, r in WORLD_CIRCLES:
        best = min(best, abs(math.hypot(x - cx, y - cy) - r))
    return best


OCCUPIED, FREE, UNKNOWN = 'occupied', 'free', 'unknown'


def cell_kind(v, meta):
    """A trinary map (map_saver: 0 occupied, 254 free, 205 unknown) by its pixel value;
    otherwise by the thresholds, as map_server reads it."""
    neg = int(meta.get('negate', 0))
    if meta.get('mode', 'trinary') == 'trinary' and not neg and v in (0, 205, 254):
        return {0: OCCUPIED, 254: FREE, 205: UNKNOWN}[v]
    p = v / 255.0 if neg else (255 - v) / 255.0
    if p > float(meta['occupied_thresh']):
        return OCCUPIED
    return FREE if p < float(meta['free_thresh']) else UNKNOWN


def cell_center(meta, h, row, col):
    res = float(meta['resolution'])
    ox, oy, oyaw = (float(v) for v in meta['origin'])
    mx, my = ox + (col + 0.5) * res, oy + (h - row - 0.5) * res
    if oyaw:
        c, s = math.cos(oyaw), math.sin(oyaw)
        mx, my = ox + c * (mx - ox) - s * (my - oy), oy + s * (mx - ox) + c * (my - oy)
    return mx, my


def map_score(run, align_world_map):
    ypath = os.path.join(run, 'map.yaml')
    if not os.path.exists(ypath):
        return {'available': False}
    meta = read_map_yaml(ypath)
    img = meta['image'] if os.path.isabs(meta['image']) else os.path.join(run, meta['image'])
    w, h, pix = read_pgm(img)
    res = float(meta['resolution'])
    ox, oy, oyaw = (float(v) for v in meta['origin'])
    neg = int(meta.get('negate', 0))
    occ_th, free_th = float(meta['occupied_thresh']), float(meta['free_thresh'])
    occupied, free, unknown, dists = 0, 0, 0, []
    for row in range(h):
        for col in range(w):
            kind = cell_kind(pix[row * w + col], meta)
            if kind == OCCUPIED:
                occupied += 1
                mx, my = cell_center(meta, h, row, col)
                if align_world_map is not None:
                    wx, wy, _ = compose(align_world_map, (mx, my, 0.0))
                    dists.append(dist_to_world(wx, wy))
            elif kind == FREE:
                free += 1
            else:
                unknown += 1
    # Nav2's map_server reads a pixel by thresholds: occupancy (255 - v) / 255 below free_thresh
    # is free. The saver's unknown pixel (205) is 0.196: unknown only if free_thresh <= 0.196.
    unknown_p = 50.0 / 255.0
    reload = 'free' if (unknown_p < free_th and not neg) else 'unknown'
    out = {'available': True, 'width': w, 'height': h, 'resolution_m': res,
           'origin': [ox, oy, oyaw], 'mode': meta.get('mode'),
           'thresholds': {'occupied': occ_th, 'free': free_th},
           'map_server_reloads_unknown_as': reload,
           'cells': {'occupied': occupied, 'free': free, 'unknown': unknown}}
    if dists:
        dists.sort()
        out['occupied_to_world_surface_m'] = {
            'median': dists[len(dists) // 2], 'p95': dists[min(len(dists) - 1,
                                                               int(0.95 * len(dists)))],
            'max': dists[-1], 'within_one_cell': sum(d <= res for d in dists) / len(dists),
            'within_two_cells': sum(d <= 2 * res for d in dists) / len(dists)}
    return out


def write_png(path, w, h, rgb_rows):
    import struct
    import zlib

    def chunk(t, d):
        crc = zlib.crc32(t + d) & 0xffffffff
        return struct.pack('>I', len(d)) + t + d + struct.pack('>I', crc)
    raw = b''.join(b'\x00' + bytes(r) for r in rgb_rows)
    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n'
                + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b''))


def render_map(map_dir, out_png, world_from_map=None, gt=None, est=None, goals=(), t_a=None,
               t_end=None, scale=4):
    """The saved map (black occupied, white free, grey unknown) with, in the map frame, the
    ground-truth base_footprint path (blue; needs world_from_map), the estimate (orange), the start
    (green) and the goals (red)."""
    meta = read_map_yaml(os.path.join(map_dir, 'map.yaml'))
    img = meta['image'] if os.path.isabs(meta['image']) else os.path.join(map_dir, meta['image'])
    w, h, pix = read_pgm(img)
    res = float(meta['resolution'])
    ox, oy, _ = (float(v) for v in meta['origin'])
    col = {OCCUPIED: (0, 0, 0), FREE: (255, 255, 255), UNKNOWN: (205, 205, 205)}
    W, H = w * scale, h * scale
    rows = [bytearray(W * 3) for _ in range(H)]
    for r in range(h):
        for c in range(w):
            rgb = bytes(col[cell_kind(pix[r * w + c], meta)]) * scale
            for k in range(scale):
                rows[r * scale + k][c * scale * 3:(c + 1) * scale * 3] = rgb

    def dot(mx, my, rgb, size=2):
        px = int((mx - ox) / res * scale)
        py = H - 1 - int((my - oy) / res * scale)
        for dy in range(-size // 2, size - size // 2):
            for dx in range(-size // 2, size - size // 2):
                x, y = px + dx, py + dy
                if 0 <= x < W and 0 <= y < H:
                    rows[y][x * 3:x * 3 + 3] = bytes(rgb)

    def path(track, to_map, rgb):
        for t, p in zip(track.t, track.p):
            if (t_a is None or t >= t_a) and (t_end is None or t <= t_end):
                q = to_map(p)
                dot(q[0], q[1], rgb)
    if gt is not None and world_from_map is not None:
        inv = inverse(tuple(world_from_map))
        path(gt, lambda p: compose(inv, p), (31, 119, 180))
    if est is not None:
        path(est, lambda p: p, (255, 127, 14))
        if len(est):
            s0 = est.near(t_a, tol=0.5) if t_a is not None else est.p[0]
            if s0 is not None:
                dot(s0[0], s0[1], (44, 160, 44), size=7)
    for g in goals:
        dot(g[0], g[1], (214, 39, 40), size=7)
    write_png(out_png, W, H, rows)
    return out_png


# ======================================================================= the run
def event_time(events, kind, index=None):
    for e in events:
        if e.get('event') == kind and (index is None or e.get('index') == index) and e.get('gt'):
            return e['gt']['t']
    return None


def score(run, map_alignment=None, map_dir=None, png=None):
    events = load_jsonl(os.path.join(run, 'events.jsonl'))
    summary = {}
    if os.path.exists(os.path.join(run, 'summary.json')):
        with open(os.path.join(run, 'summary.json')) as f:
            summary = json.load(f)
    gt = gt_track(load_jsonl(os.path.join(run, 'gt.jsonl')))
    leg = odom_track(load_jsonl(os.path.join(run, 'leg_odom.jsonl')))
    ekf = odom_track(load_jsonl(os.path.join(run, 'ekf.jsonl')))
    tf_rows = load_jsonl(os.path.join(run, 'tf.jsonl'))
    map_fp = tf_track(tf_rows, 'map_fp')
    status = load_jsonl(os.path.join(run, 'status.jsonl'))
    t_a = event_time(events, 'arm_response')
    t_end = event_time(events, 'disarmed') or (gt.t[-1] if len(gt) else None)
    out = {'schema': 'spiderx.m7.score/1', 'run': os.path.abspath(run),
           'mode': summary.get('mode'), 'done': summary.get('done'),
           'label': 'SIMULATION ONLY: Gazebo ground truth is the reference; not hardware',
           'samples': {'gt': len(gt), 'leg_odom': len(leg), 'ekf': len(ekf),
                       'map_fp': len(map_fp)}}
    if t_a is None or t_end is None or not len(gt):
        out['error'] = 'no arm time or no ground truth'
        return out
    out['t_arm'], out['t_end'] = t_a, t_end
    out['ground_truth_motion'] = gt_motion(gt, t_a, t_end)
    out['drift'] = {'leg_odometry': drift(gt, leg, t_a, t_end),
                    'ekf': drift(gt, ekf, t_a, t_end)}
    world_map = None
    if map_alignment is not None:
        world_map = tuple(map_alignment)
        out['map_alignment_source'] = 'given (the M8 run)'
    elif len(map_fp):
        world_map = alignment(gt, map_fp, t_a)
        out['map_alignment_source'] = 'this run, at the arm time'
    name = 'slam' if summary.get('mode') == 'drive' else 'amcl'
    if len(map_fp):
        out['drift'][name] = drift(gt, map_fp, t_a, t_end, align=world_map)
    out['world_from_map'] = None if world_map is None else list(world_map)
    motion = out['ground_truth_motion'] or {}
    for v in out['drift'].values():
        if v.get('available') and motion.get('path_length_m'):
            v['final_position_error_per_path_length'] = \
                v['final_position_error_m'] / motion['path_length_m']
    tracks = {'leg_odometry': leg, 'ekf': ekf}
    bounds = cycle_boundaries(status)
    out['cycles'] = per_cycle(gt, tracks, t_a, bounds, status_rows=status)
    map_dir = map_dir or run
    out['map'] = map_score(map_dir, world_map)
    out['map']['dir'] = os.path.abspath(map_dir)
    if png and out['map'].get('available'):
        out['map_png'] = render_map(map_dir, png, world_map, gt, map_fp,
                                    [g for g in summary.get('goals') or []], t_a, t_end)
    goals = summary.get('goals') or []
    if goals:
        res = []
        for i, g in enumerate(goals):
            t_r = event_time(events, 'goal_result', index=i)
            r = {'index': i, 'goal_map': g,
                 'result': next((x for x in summary.get('goal_results', [])
                                 if x.get('index') == i), None)}
            if t_r is not None and world_map is not None:
                gw = compose(world_map, (g[0], g[1], 0.0))
                p = gt.near(t_r, tol=0.5)
                r['goal_world'] = [gw[0], gw[1]]
                if p is not None:
                    r['gt_at_result'] = list(p)
                    r['gt_distance_to_goal_m'] = math.hypot(p[0] - gw[0], p[1] - gw[1])
            res.append(r)
        out['goals'] = res
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run')
    ap.add_argument('--map-alignment', help='an M8 score.json: its world_from_map')
    ap.add_argument('--map-dir', help='the directory of map.yaml (default: the run)')
    ap.add_argument('--png', help='render the map, the paths and the goals to this PNG')
    ap.add_argument('--out')
    args = ap.parse_args(argv)
    align = None
    if args.map_alignment:
        with open(args.map_alignment) as f:
            align = json.load(f)['world_from_map']
    out = score(args.run, align, args.map_dir, args.png)
    text = json.dumps(out, indent=1, sort_keys=True)
    if args.out:
        with open(args.out, 'w') as f:
            f.write(text + '\n')
    print(text)
    return 0 if 'error' not in out else 3


if __name__ == '__main__':
    sys.exit(main())
