"""Shared data model and drawing code for the fleet plots.

Used by the end-of-run report (trajectory.py) and the live window (live_plot.py),
so both always show the same five plots:

  1. XY       top-down path (east vs north)
  2. Z        altitude vs time
  3. Roll     actual (solid) vs desired (dashed) vs time
  4. Pitch    actual (solid) vs desired (dashed) vs time
  5. Yaw      actual (solid) vs desired (dashed) vs time
  6. Throttle actual (solid) vs desired (dashed) vs time, in percent
"""

import csv
import math
from pathlib import Path

METRES_PER_DEGREE = 111319.5
ANGLES = ('roll', 'pitch', 'yaw')


def quaternion_to_euler_deg(w, x, y, z):
    """Quaternion [w, x, y, z] -> (roll, pitch, yaw) in degrees, yaw in 0..360."""
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw) % 360.0


class FleetData:
    """Raw samples per drone (system id). Times are the autopilot's boot time."""

    def __init__(self):
        self.pos = {}   # sid -> [(t, lat, lon, alt)]
        self.att = {}   # sid -> [(t, roll, pitch, yaw)]  measured
        self.tgt = {}   # sid -> [(t, roll, pitch, yaw)]  desired (attitude controller target)
        self.thr = {}       # sid -> [(t, percent)]  measured throttle (VFR_HUD)
        self.thr_tgt = {}   # sid -> [(t, percent)]  desired throttle (ATTITUDE_TARGET thrust)
        self._origin = None

    def add_position(self, sid, t, lat, lon, alt):
        self.pos.setdefault(sid, []).append((t, lat, lon, alt))

    def add_attitude(self, sid, t, roll, pitch, yaw):
        self.att.setdefault(sid, []).append((t, roll, pitch, yaw))

    def add_target(self, sid, t, roll, pitch, yaw):
        self.tgt.setdefault(sid, []).append((t, roll, pitch, yaw))

    def add_throttle(self, sid, t, percent):
        self.thr.setdefault(sid, []).append((t, percent))

    def add_throttle_target(self, sid, t, percent):
        self.thr_tgt.setdefault(sid, []).append((t, percent))

    def empty(self):
        return not any(self.pos.values())

    def local(self):
        """Return a Run: metres from a common origin and seconds from the first sample."""
        starts = [rows[0][0] for group in (self.pos, self.att, self.tgt, self.thr, self.thr_tgt)
                  for rows in group.values() if rows]
        t0 = min(starts) if starts else 0.0
        if self._origin is None:
            ids = [sid for sid, rows in self.pos.items() if rows]
            if ids:
                first = self.pos[1 if 1 in ids else min(ids)][0]
                self._origin = (first[1], first[2])   # fixed once chosen, so live plots do not jump
        lat0, lon0 = self._origin or (0.0, 0.0)
        cos_lat = math.cos(math.radians(lat0))
        run = Run()
        for sid, rows in self.pos.items():
            run.tracks[sid] = (
                [r[0] - t0 for r in rows],
                [(r[2] - lon0) * METRES_PER_DEGREE * cos_lat for r in rows],   # east
                [(r[1] - lat0) * METRES_PER_DEGREE for r in rows],             # north
                [r[3] for r in rows],
                [r[1] for r in rows], [r[2] for r in rows])
        for source, target in ((self.att, run.att), (self.tgt, run.tgt)):
            for sid, rows in source.items():
                target[sid] = tuple([r[i] - (t0 if i == 0 else 0) for r in rows]
                                    for i in range(4))
        for source, target in ((self.thr, run.thr), (self.thr_tgt, run.thr_tgt)):
            for sid, rows in source.items():
                target[sid] = ([r[0] - t0 for r in rows], [r[1] for r in rows])
        return run


class Run:
    """tracks[sid] = (t, east, north, alt, lat, lon); att/tgt[sid] = (t, roll, pitch, yaw);
    thr/thr_tgt[sid] = (t, percent)."""

    def __init__(self):
        self.tracks, self.att, self.tgt = {}, {}, {}
        self.thr, self.thr_tgt = {}, {}


# --------------------------------------------------------------------------- CSV

def write_run(run, out_dir):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    for sid, (t, east, north, alt, lat, lon) in run.tracks.items():
        with open(out_dir / f'drone_{sid}_position.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_s', 'lat', 'lon', 'north_m', 'east_m', 'alt_m'])
            for row in zip(t, lat, lon, north, east, alt):
                w.writerow([f'{row[0]:.3f}', f'{row[1]:.7f}', f'{row[2]:.7f}',
                            f'{row[3]:.3f}', f'{row[4]:.3f}', f'{row[5]:.3f}'])
    for suffix, source in (('attitude', run.att), ('attitude_target', run.tgt)):
        for sid, columns in source.items():
            with open(out_dir / f'drone_{sid}_{suffix}.csv', 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t_s', 'roll_deg', 'pitch_deg', 'yaw_deg'])
                for row in zip(*columns):
                    w.writerow([f'{row[0]:.3f}'] + [f'{v:.2f}' for v in row[1:]])
    for suffix, source in (('throttle', run.thr), ('throttle_target', run.thr_tgt)):
        for sid, columns in source.items():
            with open(out_dir / f'drone_{sid}_{suffix}.csv', 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t_s', 'throttle_pct'])
                for row in zip(*columns):
                    w.writerow([f'{row[0]:.3f}', f'{row[1]:.2f}'])


def read_run(run_dir):
    run_dir = Path(run_dir)
    run = Run()

    def read(path, names):
        with open(path, newline='') as f:
            rows = list(csv.DictReader(f))
        return tuple([float(r[n]) for r in rows] for n in names)

    for path in sorted(run_dir.glob('drone_*_position.csv')):
        sid = int(path.name.split('_')[1])
        t, lat, lon, north, east, alt = read(
            path, ('t_s', 'lat', 'lon', 'north_m', 'east_m', 'alt_m'))
        run.tracks[sid] = (t, east, north, alt, lat, lon)
    for suffix, target in (('attitude', run.att), ('attitude_target', run.tgt)):
        for path in sorted(run_dir.glob(f'drone_*_{suffix}.csv')):
            sid = int(path.name.split('_')[1])
            target[sid] = read(path, ('t_s', 'roll_deg', 'pitch_deg', 'yaw_deg'))
    for suffix, target in (('throttle', run.thr), ('throttle_target', run.thr_tgt)):
        for path in sorted(run_dir.glob(f'drone_*_{suffix}.csv')):
            sid = int(path.name.split('_')[1])
            target[sid] = read(path, ('t_s', 'throttle_pct'))
    return run


# ------------------------------------------------------------------------ drawing

def colour_for(plt, sid, count):
    if count <= 10:
        return plt.get_cmap('tab10')((sid - 1) % 10)
    return plt.get_cmap('hsv')(((sid - 1) % count) / count)


def _break_wraps(t, values, jump=180.0):
    """Insert NaN where an angle wraps (359 -> 0) so no line crosses the plot."""
    out_t, out_v = [], []
    for i, (tt, vv) in enumerate(zip(t, values)):
        if i and abs(vv - values[i - 1]) > jump:
            out_t.append(float('nan'))
            out_v.append(float('nan'))
        out_t.append(tt)
        out_v.append(vv)
    return out_t, out_v


def draw_xy(ax, run, colours):
    ax.clear()
    for sid, (_t, east, north, _alt, _la, _lo) in sorted(run.tracks.items()):
        if not east:
            continue
        ax.plot(east, north, color=colours(sid), label=f'Drone {sid}', linewidth=1.4)
        ax.plot(east[:1], north[:1], 'o', color=colours(sid), markersize=5)
        ax.plot(east[-1:], north[-1:], 's', color=colours(sid), markersize=6)
    ax.set_xlabel('East (m)')
    ax.set_ylabel('North (m)')
    ax.set_title('Top-down path (circle = start, square = now/end)')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(True, alpha=0.3)
    if 0 < len(run.tracks) <= 10:
        ax.legend(loc='best', fontsize='small')


def draw_altitude(ax, run, colours):
    ax.clear()
    for sid, (t, _e, _n, alt, _la, _lo) in sorted(run.tracks.items()):
        ax.plot(t, alt, color=colours(sid), label=f'Drone {sid}', linewidth=1.3)
    ax.set_xlabel('Time (s)')
    ax.set_ylabel('Altitude above home (m)')
    ax.set_title('Altitude (Z)')
    ax.grid(True, alpha=0.3)
    if 0 < len(run.tracks) <= 10:
        ax.legend(loc='best', fontsize='small')


def draw_angle(ax, run, colours, name):
    """Actual (solid) vs desired (dashed) for 'roll', 'pitch' or 'yaw'."""
    from matplotlib.lines import Line2D
    ax.clear()
    index = 1 + ANGLES.index(name)
    wraps = name == 'yaw'
    ids = sorted(set(run.att) | set(run.tgt))
    for sid in ids:
        for source, style, width in ((run.tgt, '--', 1.0), (run.att, '-', 1.4)):
            if sid not in source:
                continue
            t, values = source[sid][0], source[sid][index]
            if wraps:
                t, values = _break_wraps(t, values)
            ax.plot(t, values, style, color=colours(sid), linewidth=width,
                    label=f'Drone {sid}' if style == '-' else None)
    ax.set_xlabel('Time (s)')
    ax.set_ylabel(f'{name.capitalize()} (deg)')
    ax.set_title(f'{name.capitalize()}: actual (solid) vs desired (dashed)')
    if wraps:
        ax.set_ylim(0, 360)
        ax.set_yticks(range(0, 361, 45))
    ax.grid(True, alpha=0.3)
    handles = [Line2D([], [], color='k', linestyle='-', label='actual'),
               Line2D([], [], color='k', linestyle='--', label='desired')]
    if 0 < len(ids) <= 10:
        handles = [Line2D([], [], color=colours(sid), label=f'Drone {sid}')
                   for sid in ids] + handles
    ax.legend(handles=handles, loc='best', fontsize='small')


def draw_throttle(ax, run, colours):
    """Actual (solid) vs desired (dashed) throttle in percent."""
    from matplotlib.lines import Line2D
    ax.clear()
    ids = sorted(set(run.thr) | set(run.thr_tgt))
    for sid in ids:
        for source, style, width in ((run.thr_tgt, '--', 1.0), (run.thr, '-', 1.4)):
            if sid in source:
                ax.plot(source[sid][0], source[sid][1], style, color=colours(sid),
                        linewidth=width)
    ax.set_xlabel('Time (s)')
    ax.set_ylabel('Throttle (%)')
    ax.set_title('Throttle: actual (solid) vs desired (dashed)')
    ax.set_ylim(0, 100)
    ax.grid(True, alpha=0.3)
    handles = [Line2D([], [], color='k', linestyle='-', label='actual (VFR_HUD)'),
               Line2D([], [], color='k', linestyle='--', label='desired (attitude target)')]
    if 0 < len(ids) <= 10:
        handles = [Line2D([], [], color=colours(sid), label=f'Drone {sid}')
                   for sid in ids] + handles
    ax.legend(handles=handles, loc='best', fontsize='small')


def draw_all(axes, run, colours):
    """axes = dict with keys xy, z, roll, pitch, yaw, throttle."""
    draw_xy(axes['xy'], run, colours)
    draw_altitude(axes['z'], run, colours)
    for name in ANGLES:
        draw_angle(axes[name], run, colours, name)
    draw_throttle(axes['throttle'], run, colours)


def save_run_plots(run, out_dir):
    """Write one PNG per plot into out_dir; return the list of files made."""
    import matplotlib
    matplotlib.use('Agg')       # file output only; no display needed
    import matplotlib.pyplot as plt
    out_dir = Path(out_dir)
    count = max(len(run.tracks), 1)

    def colours(sid):
        return colour_for(plt, sid, count)

    jobs = [('trajectory_xy.png', lambda ax: draw_xy(ax, run, colours), (7, 7)),
            ('altitude.png', lambda ax: draw_altitude(ax, run, colours), (9, 4.5))]
    for name in ANGLES:
        jobs.append((f'{name}.png', lambda ax, n=name: draw_angle(ax, run, colours, n), (9, 4.5)))
    jobs.append(('throttle.png', lambda ax: draw_throttle(ax, run, colours), (9, 4.5)))
    made = []
    for filename, draw, size in jobs:
        fig, ax = plt.subplots(figsize=size)
        draw(ax)
        fig.tight_layout()
        fig.savefig(out_dir / filename, dpi=150)
        plt.close(fig)
        made.append(filename)
    return made
