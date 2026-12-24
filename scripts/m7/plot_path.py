#!/usr/bin/env python3
"""Top view of one scripts/m7 run: the walked path (Gazebo ground truth) after each gait cycle,
the planned path and the Nav2 goals.

  plot_path.py RUN_DRIVER_DIR OUT.png [--title T] [--note CYCLE=TEXT ...] [--tolerance 0.08]

Distances are from the pose at the arm, in cm: x to the robot's right, y ahead of it, which are the
world's axes in spiderx_fortress.sdf. The planned path needs the node's `planned_pose` (runs with
`steering:=true`). Goals are in the map frame, which is the world frame on a run-A map.
A note that starts with '<' goes to the left of its point. Needs matplotlib.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import score_m7 as sc  # noqa: E402

INK, MUTED, GRID, SURFACE = '#0b0b0b', '#52514e', '#e1e0d9', '#fcfcfb'
BLUE, SWAY = '#2a78d6', '#b7d3f6'


def tracks(run):
    """(start pose, sway samples, pose after each cycle, planned pose after each cycle, goals)."""
    gt = sc.gt_track(sc.load_jsonl(os.path.join(run, 'gt.jsonl')))
    status = sc.load_jsonl(os.path.join(run, 'status.jsonl'))
    events = sc.load_jsonl(os.path.join(run, 'events.jsonl'))
    t0 = sc.event_time(events, 'arm_response')
    t1 = sc.event_time(events, 'disarmed') or gt.t[-1]
    w0 = gt.near(t0)
    ends = [t for t, _, _ in sc.cycle_boundaries(status)]
    walked = [w0] + [gt.near(t, 0.3) for t in ends]
    base = sc.compose(w0, sc.inverse(sc.FP_IN_BODY))         # base_link at the arm
    planned = []
    for t in [t0] + ends:
        poses = [r['planned_pose'] for r in status
                 if r.get('planned_pose') and (r.get('sim_s') or 0) <= t]
        if t == t0 and not poses:
            poses = [(0.0, 0.0, 0.0)]
        if poses:
            planned.append(sc.compose(sc.compose(base, tuple(poses[-1])), sc.FP_IN_BODY))
    goals = next((e.get('goals') or [] for e in events if e['event'] == 'start'), [])
    sway = [p for t, p in zip(gt.t, gt.p) if t0 <= t <= t1][::20]
    return w0, sway, walked, planned, goals


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run')
    ap.add_argument('out')
    ap.add_argument('--title', default='SpiderX: planned and walked path')
    ap.add_argument('--note', action='append', default=[], metavar='CYCLE=TEXT')
    ap.add_argument('--tolerance', type=float, default=0.08)
    args = ap.parse_args(argv)
    notes = [(int(i), text) for i, text in (n.split('=', 1) for n in args.note)]
    w0, sway, walked, planned, goals = tracks(args.run)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    def rel(p):
        return (p[0] - w0[0]) * 100, (p[1] - w0[1]) * 100

    plt.rcParams.update({'font.family': 'DejaVu Sans', 'text.color': INK, 'xtick.color': MUTED,
                         'axes.labelcolor': MUTED, 'ytick.color': MUTED})
    fig, ax = plt.subplots(facecolor=SURFACE)
    ax.set_facecolor(SURFACE)
    for k, g in enumerate(goals):
        x, y = rel(g)
        ax.add_patch(plt.Circle((x, y), args.tolerance * 100, fc='#f0efe9', ec=MUTED, lw=1.0,
                                ls=(0, (4, 3)), zorder=0,
                                label='goal, with its %g cm tolerance' % (args.tolerance * 100)
                                if k == 0 else None))
        ax.plot([x], [y], '+', ms=9, mew=1.5, color=INK, zorder=1)
        ax.annotate('goal %d' % (k + 1), (x, y + args.tolerance * 100), xytext=(0, 5), ha='center',
                    textcoords='offset points', fontsize=10, zorder=5)
    ax.plot(*zip(*[rel(p) for p in sway]), '-', lw=1.0, color=SWAY, zorder=1,
            label='body sway during the steps')
    ax.plot(*zip(*[rel(p) for p in walked]), '-', lw=2.0, color=BLUE, zorder=2)
    ax.plot(*zip(*[rel(p) for p in walked]), 'o', ms=6, color=BLUE, zorder=3,
            label='walked in Gazebo, after each cycle')
    if planned:
        ax.plot(*zip(*[rel(p) for p in planned]), 'o', ms=12, mfc='none', mec=INK, mew=1.2,
                zorder=4, label='planned steps added up, without feedback')
    for p in walked:
        (x, y), h = rel(p), p[2]
        ax.annotate('', xy=(x + 2.4 * math.cos(h), y + 2.4 * math.sin(h)), xytext=(x, y), zorder=2,
                    arrowprops={'arrowstyle': '-|>', 'color': MUTED, 'lw': 1.1})
    for i, text in notes:
        left = text.startswith('<')
        ax.annotate(text.lstrip('<'), rel(walked[i]), xytext=(-14 if left else 16, -4),
                    ha='right' if left else 'left', textcoords='offset points', fontsize=10,
                    zorder=5)
    pts = [rel(p) for p in sway + walked + planned]
    pad = args.tolerance * 100
    pts += [(rel(g)[0] + s * pad, rel(g)[1] + s * pad) for g in goals for s in (-1, 1)]
    xs, ys = zip(*pts)
    x0, x1 = min(xs) - (17 if any(t.startswith('<') for _, t in notes) else 4), max(xs) + 13
    y0, y1 = min(ys) - 3, max(ys) + 4
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    scale = 8.0 / max(x1 - x0, y1 - y0)                      # the longer side is 8 inches
    fig.set_size_inches(max((x1 - x0) * scale + 0.9, 6.4), (y1 - y0) * scale + 2.2)
    ax.set_aspect('equal')
    ax.grid(color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.tick_params(length=0)
    ax.set_xlabel('right of the start (cm)')
    ax.set_ylabel('ahead of the start (cm)')
    inch = 1.0 / fig.get_size_inches()[1]
    rows = 3 + bool(goals)
    fig.legend(frameon=False, loc='lower left', bbox_to_anchor=(0.02, 0.0), fontsize=9.5)
    fig.text(0.02, 1 - 0.3 * inch, args.title, fontsize=13, fontweight='bold')
    fig.text(0.02, 1 - 0.55 * inch, 'Simulation only, seen from above. Arrows: where the robot '
             'faced after each cycle.', fontsize=9.5, color=MUTED)
    fig.tight_layout(rect=(0, (0.1 + 0.22 * rows) * inch, 1, 1 - 0.6 * inch))
    fig.savefig(args.out, dpi=170, facecolor=SURFACE)


if __name__ == '__main__':
    main()
