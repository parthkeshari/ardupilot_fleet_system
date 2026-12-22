"""Compare run summaries side by side (e.g. MuJoCo vs PyBullet vs Gazebo).

  python -m ardupilot_fleet.compare build/trajectories/<runA> build/trajectories/<runB> ...
  python -m ardupilot_fleet.compare --plot out.png <run dirs or run_summary.json files>

Prints one column per run with the fleet-mean metrics from run_summary.json.
--plot also overlays drone 1's altitude, path and roll/pitch (actual solid, desired dashed).
"""

import argparse
import json
import sys
from pathlib import Path

ROWS = [
    ('max_alt_m', 'max altitude (m)'), ('alt_overshoot_m', 'altitude overshoot (m)'),
    ('climb_time_to_90pct_s', 'climb time to 90% (s)'), ('max_climb_rate_mps', 'max climb rate (m/s)'),
    ('max_descent_rate_mps', 'max descent rate (m/s)'), ('path_length_m', 'path length (m)'),
    ('max_range_m', 'max range (m)'), ('final_home_error_m', 'final home error (m)'),
    ('max_abs_roll_deg', 'max |roll| (deg)'), ('max_abs_pitch_deg', 'max |pitch| (deg)'),
    ('roll_rmse_deg', 'roll tracking RMSE (deg)'), ('pitch_rmse_deg', 'pitch tracking RMSE (deg)'),
    ('yaw_rmse_deg', 'yaw tracking RMSE (deg)'), ('duration_s', 'flight duration (s)'),
]


def load(path):
    path = Path(path)
    if path.is_dir():
        path = path / 'run_summary.json'
    return path, json.loads(path.read_text(encoding='utf-8'))


def label(path, data):
    return f"{data['simulator']['name']} ({path.parent.name})"


def table(runs):
    labels = [label(p, d) for p, d in runs]
    width = max(len(s) for s in labels + [name for _k, name in ROWS]) + 2
    lines = [''.ljust(width) + ''.join(s.ljust(width) for s in labels)]
    meta = [('drones', lambda d: d['run']['drone_count']), ('status', lambda d: d['run']['status']),
            ('physics step (s)', lambda d: d['simulator'].get('physics_step_s')),
            ('sim time (s)', lambda d: d['run']['sim_time_s']), ('wall time (s)', lambda d: d['run']['wall_time_s']),
            ('sim / wall', lambda d: d['run']['sim_over_wall'])]
    for name, get in meta:
        lines.append(name.ljust(width) + ''.join(str(get(d)).ljust(width) for _p, d in runs))
    lines.append('-' * width * (len(runs) + 1))
    for key, name in ROWS:
        cells = []
        for _p, d in runs:
            stat = d['fleet'].get(key)
            cells.append('-' if not stat else f"{stat['mean']:.3f}")
        if any(c != '-' for c in cells):
            lines.append(name.ljust(width) + ''.join(c.ljust(width) for c in cells))
    return '\n'.join(lines)


def overlay(runs, out, sid='1'):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 2, figsize=(13, 8))
    colour = plt.get_cmap('tab10')
    for i, (p, d) in enumerate(runs):
        s = d['series']['drones'].get(sid)
        if not s:
            continue
        t = s_t = d['series']['t_s']
        c, name = colour(i), label(p, d)
        axes[0, 0].plot(s['east_m'], s['north_m'], color=c, label=name)
        axes[0, 1].plot(s_t, s['alt_m'], color=c, label=name)
        for ax, key in ((axes[1, 0], 'roll_deg'), (axes[1, 1], 'pitch_deg')):
            if key in s:
                ax.plot(t, s[key], color=c, label=name)
                ax.plot(t, s[key + '_target'], '--', color=c, linewidth=0.9)
    for ax, title, x, y in ((axes[0, 0], 'Path', 'East (m)', 'North (m)'), (axes[0, 1], 'Altitude', 'Time (s)', 'm'),
                            (axes[1, 0], 'Roll (dashed = desired)', 'Time (s)', 'deg'),
                            (axes[1, 1], 'Pitch (dashed = desired)', 'Time (s)', 'deg')):
        ax.set_title(f'Drone {sid}: {title}')
        ax.set_xlabel(x)
        ax.set_ylabel(y)
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize='small')
    axes[0, 0].set_aspect('equal', adjustable='datalim')
    fig.tight_layout()
    fig.savefig(out, dpi=140)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('runs', nargs='+', help='run directories or run_summary.json files')
    parser.add_argument('--plot', help='also write an overlay PNG here')
    args = parser.parse_args()
    try:
        runs = [load(r) for r in args.runs]
    except (OSError, ValueError) as error:
        sys.exit(f'Cannot read a run summary: {error}')
    print(table(runs))
    if args.plot:
        overlay(runs, args.plot)
        print(f'Overlay written to {args.plot}')


if __name__ == '__main__':
    main()
