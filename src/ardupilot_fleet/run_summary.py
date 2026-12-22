"""One summary file per run: which simulator, its settings, and the metrics to compare runs.

Written next to the CSVs as <run_dir>/run_summary.json by TrajectoryRecorder.save()
(skip with --no-summary). It holds:

  simulator   name, version, physics step, vehicle model constants
  run         drone count, route, spawn layout, flags, params, wall/sim time, git commit, status
  fleet       metrics averaged / maximised over the drones
  drones      the same metrics per drone
  series      every drone resampled onto a common time grid (for overlay plots)

Compare runs:  python -m ardupilot_fleet.compare <run_dir> <run_dir> ...
"""

import json
import math
import platform
import subprocess
import time
from importlib import metadata
from pathlib import Path

import numpy as np

from .config import PROJECT_ROOT

SCHEMA = 1
SERIES_STEP_S = 0.25


def simulator_info(name, step_s=None):
    """Name, library version and the physics settings that matter for a comparison."""
    info = {'name': name or 'none', 'physics_step_s': step_s}
    package = {'mujoco': 'mujoco', 'pybullet': 'pybullet'}.get(name)
    if package:
        try:
            info['version'] = metadata.version(package)
        except metadata.PackageNotFoundError:
            pass
    if name in ('mujoco', 'pybullet'):
        from . import quad_model as q
        info['vehicle'] = {k: getattr(q, k) for k in (
            'MASS', 'INERTIA', 'ARM', 'T_MAX', 'THRUST_EXPO', 'YAW_K', 'MOTOR_TAU',
            'LIN_DRAG', 'ANG_DRAG')}
    return info


def _git_commit():
    try:
        out = subprocess.run(['git', 'rev-parse', '--short', 'HEAD'], cwd=PROJECT_ROOT,
                             capture_output=True, text=True, timeout=5)
        return out.stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


def _wrap(delta_deg):
    return (np.asarray(delta_deg) + 180.0) % 360.0 - 180.0


def _round(value, digits=3):
    return None if value is None or not math.isfinite(value) else round(float(value), digits)


def drone_metrics(sid, run, target_alt=None):
    t, east, north, alt, _la, _lo = (np.asarray(v, dtype=float) for v in run.tracks[sid])
    m = {'samples': int(len(t))}
    if len(t) < 2:
        return m
    steps = np.hypot(np.diff(east), np.diff(north))
    flying = alt > 0.3
    m.update({
        'duration_s': _round(t[-1] - t[0]),
        'position_rate_hz': _round((len(t) - 1) / (t[-1] - t[0]), 2),
        'max_alt_m': _round(alt.max()),
        'final_alt_m': _round(alt[-1]),
        'path_length_m': _round(steps.sum()),
        'max_range_m': _round(np.hypot(east - east[0], north - north[0]).max()),
        'final_home_error_m': _round(math.hypot(east[-1] - east[0], north[-1] - north[0])),
    })
    if target_alt:
        m['alt_overshoot_m'] = _round(alt.max() - target_alt)
        reached = np.nonzero(alt >= 0.9 * target_alt)[0]
        started = np.nonzero(flying)[0]
        if len(reached) and len(started):
            m['climb_time_to_90pct_s'] = _round(t[reached[0]] - t[started[0]])
    if flying.any():
        sink = np.diff(alt) / np.maximum(np.diff(t), 1e-3)
        m['max_descent_rate_mps'] = _round(max(0.0, -sink.min()))
        m['max_climb_rate_mps'] = _round(max(0.0, sink.max()))
    if sid in run.att:
        ta, roll, pitch, yaw = (np.asarray(v, dtype=float) for v in run.att[sid])
        m['max_abs_roll_deg'] = _round(np.abs(roll).max(), 2)
        m['max_abs_pitch_deg'] = _round(np.abs(pitch).max(), 2)
        if sid in run.tgt and len(run.tgt[sid][0]) > 1:
            tt, r_t, p_t, y_t = (np.asarray(v, dtype=float) for v in run.tgt[sid])
            inside = (ta >= tt[0]) & (ta <= tt[-1])
            if inside.any():
                m['roll_rmse_deg'] = _round(np.sqrt(np.mean((roll[inside] - np.interp(ta[inside], tt, r_t)) ** 2)), 3)
                m['pitch_rmse_deg'] = _round(np.sqrt(np.mean((pitch[inside] - np.interp(ta[inside], tt, p_t)) ** 2)), 3)
                dy = _wrap(yaw[inside] - np.interp(ta[inside], tt, np.degrees(np.unwrap(np.radians(y_t)))))
                m['yaw_rmse_deg'] = _round(np.sqrt(np.mean(dy ** 2)), 3)
    return m


def _series(sid, run, grid):
    """Resample one drone onto the shared time grid (NaN outside its data -> null)."""
    def sample(t, v):
        t, v = np.asarray(t, dtype=float), np.asarray(v, dtype=float)
        out = np.interp(grid, t, v)
        out[(grid < t[0]) | (grid > t[-1])] = np.nan
        return [None if not math.isfinite(x) else round(float(x), 3) for x in out]

    def sample_angle(t, v):          # unwrap so interpolation never crosses 359 -> 0
        return sample(t, np.degrees(np.unwrap(np.radians(v))))

    t, east, north, alt = run.tracks[sid][:4]
    s = {'north_m': sample(t, north), 'east_m': sample(t, east), 'alt_m': sample(t, alt)}
    for key, source in (('', run.att), ('_target', run.tgt)):
        if sid in source:
            ta, roll, pitch, yaw = source[sid]
            s['roll_deg' + key] = sample(ta, roll)
            s['pitch_deg' + key] = sample(ta, pitch)
            s['yaw_deg' + key] = [None if x is None else round(x % 360.0, 3) for x in sample_angle(ta, yaw)]
    return s


def build_summary(run, meta):
    """meta: simulator (dict from simulator_info), count, route, points, args, params,
    target_alt, wall_s, status."""
    target_alt = meta.get('target_alt')
    drones = {str(sid): drone_metrics(sid, run, target_alt) for sid in sorted(run.tracks)}
    ends = [max(r[0][-1] for r in group.values() if r[0])
            for group in (run.tracks, run.att, run.tgt) if any(r[0] for r in group.values())]
    sim_s = max(ends) if ends else 0.0
    fleet = {}
    keys = sorted({k for d in drones.values() for k, v in d.items() if isinstance(v, (int, float))})
    for key in keys:
        vals = [d[key] for d in drones.values() if d.get(key) is not None]
        if vals:
            fleet[key] = {'mean': _round(np.mean(vals)), 'max': _round(np.max(vals)), 'min': _round(np.min(vals))}
    wall = meta.get('wall_s')
    grid = np.arange(0.0, sim_s + SERIES_STEP_S, SERIES_STEP_S)
    return {
        'schema': SCHEMA,
        'simulator': meta['simulator'],
        'run': {
            'timestamp': time.strftime('%Y-%m-%dT%H:%M:%S'),
            'status': meta.get('status', 'ok'),
            'drone_count': meta.get('count'),
            'target_alt_m': target_alt,
            'route_forward_right_m': [list(map(float, p)) for p in meta.get('route', [])],
            'spawns_north_east_alt_heading': [list(map(float, p)) for p in meta.get('points', [])],
            'flags': meta.get('args', {}),
            'ardupilot_params': meta.get('params') or {},
            'sim_time_s': _round(sim_s),
            'wall_time_s': _round(wall, 1),
            'sim_over_wall': _round(sim_s / wall, 3) if wall else None,
            'git_commit': _git_commit(),
            'host': platform.node(),
        },
        'fleet': fleet,
        'drones': drones,
        'series': {'step_s': SERIES_STEP_S, 't_s': [round(float(x), 3) for x in grid],
                   'drones': {str(sid): _series(sid, run, grid) for sid in sorted(run.tracks)}},
    }


def write_summary(run, meta, out_dir):
    path = Path(out_dir) / 'run_summary.json'
    path.write_text(json.dumps(build_summary(run, meta), indent=1) + '\n', encoding='utf-8')
    return path
