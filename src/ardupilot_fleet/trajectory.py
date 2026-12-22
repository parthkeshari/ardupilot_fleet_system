"""Record each drone's position and attitude (actual and desired), then save CSVs and plots.

Every run writes build/trajectories/<timestamp>/ with:
  drone_N_position.csv         t_s, lat, lon, north_m, east_m, alt_m
  drone_N_attitude.csv         t_s, roll_deg, pitch_deg, yaw_deg      (measured)
  drone_N_attitude_target.csv  t_s, roll_deg, pitch_deg, yaw_deg      (desired)
  drone_N_throttle.csv         t_s, throttle_pct                      (measured, VFR_HUD)
  drone_N_throttle_target.csv  t_s, throttle_pct                      (desired, attitude target)
  run_summary.json             simulator + settings + comparison metrics (see run_summary.py)
  trajectory_xy.png            top-down path
  altitude.png                 altitude (Z) vs time
  roll.png, pitch.png, yaw.png actual vs desired vs time
  throttle.png                 actual vs desired throttle vs time

Replot an old run (e.g. on a machine without a display):
  python -m ardupilot_fleet.trajectory build/trajectories/<timestamp>
"""

import math
import sys
import time
from pathlib import Path

from .config import BUILD_DIR
from .plotting import FleetData, quaternion_to_euler_deg, read_run, save_run_plots, write_run

MAV_CMD_SET_MESSAGE_INTERVAL = 511
MAVLINK_MSG_ID_ATTITUDE_TARGET = 83


class TrajectoryRecorder:
    """Collects MAVLink samples through VehicleConnection.listener."""

    def __init__(self, fleet):
        self.data = FleetData()
        self.out_dir = BUILD_DIR / 'trajectories' / time.strftime('%Y%m%d-%H%M%S')
        self._live = None
        self._last_flush = 0.0
        self._last_t = {}       # latest autopilot boot time per drone (VFR_HUD has no timestamp)
        for connection in fleet:
            connection.listener = self.on_message
        self._request_desired_attitude(fleet)

    @staticmethod
    def _request_desired_attitude(fleet):
        """ATTITUDE_TARGET is not in ArduPilot's default telemetry streams; ask for it."""
        interval_us = 100000 if len(fleet) <= 15 else 250000   # 10 Hz, or 4 Hz for big fleets
        for connection in fleet:
            connection.mav.command_long_send(
                connection.target_system, connection.target_component,
                MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                MAVLINK_MSG_ID_ATTITUDE_TARGET, interval_us, 0, 0, 0, 0, 0)

    def start_live(self):
        """Stream samples to <out_dir>/live.log for the live_plot window to tail."""
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self._live = open(self.out_dir / 'live.log', 'w')
        return self.out_dir / 'live.log'

    def close_live(self):
        if self._live is not None:
            self._live.write('end\n')
            self._live.close()
            self._live = None

    def _live_write(self, line):
        # Never block or fail the mission because of the live view.
        if self._live is None:
            return
        try:
            self._live.write(line)
            now = time.monotonic()
            if now - self._last_flush > 0.2:
                self._live.flush()
                self._last_flush = now
        except (OSError, ValueError):
            self._live = None

    def on_message(self, system_id, message):
        kind = message.get_type()
        if hasattr(message, 'time_boot_ms'):
            self._last_t[system_id] = message.time_boot_ms / 1000.0
        if kind == 'GLOBAL_POSITION_INT':
            if message.lat == 0 and message.lon == 0:
                return          # no GPS fix yet
            t = message.time_boot_ms / 1000.0
            lat, lon = message.lat / 1e7, message.lon / 1e7
            alt = message.relative_alt / 1000.0
            self.data.add_position(system_id, t, lat, lon, alt)
            self._live_write(f'p,{system_id},{t:.3f},{lat:.7f},{lon:.7f},{alt:.3f}\n')
        elif kind == 'ATTITUDE':
            t = message.time_boot_ms / 1000.0
            roll, pitch = math.degrees(message.roll), math.degrees(message.pitch)
            yaw = math.degrees(message.yaw) % 360.0
            self.data.add_attitude(system_id, t, roll, pitch, yaw)
            self._live_write(f'a,{system_id},{t:.3f},{roll:.2f},{pitch:.2f},{yaw:.2f}\n')
        elif kind == 'ATTITUDE_TARGET':
            t = message.time_boot_ms / 1000.0
            w, x, y, z = message.q
            roll, pitch, yaw = quaternion_to_euler_deg(w, x, y, z)
            self.data.add_target(system_id, t, roll, pitch, yaw)
            self._live_write(f'd,{system_id},{t:.3f},{roll:.2f},{pitch:.2f},{yaw:.2f}\n')
            percent = message.thrust * 100.0
            self.data.add_throttle_target(system_id, t, percent)
            self._live_write(f'u,{system_id},{t:.3f},{percent:.2f}\n')
        elif kind == 'VFR_HUD':
            t = self._last_t.get(system_id)
            if t is not None:       # stamp with the drone's latest known boot time
                self.data.add_throttle(system_id, t, float(message.throttle))
                self._live_write(f'v,{system_id},{t:.3f},{float(message.throttle):.2f}\n')

    def save(self, out_dir=None, summary_meta=None):
        """Write CSVs and plots; return the output directory (or None if empty).

        summary_meta (see run_summary.build_summary) also writes run_summary.json.
        """
        self.close_live()
        if self.data.empty():
            print('Trajectory: no position samples were recorded.')
            return None
        out_dir = Path(out_dir) if out_dir else self.out_dir
        run = self.data.local()
        write_run(run, out_dir)
        print(f'Trajectory data saved to {out_dir}')
        if summary_meta is not None:
            from .run_summary import write_summary
            print(f'Run summary saved to {write_summary(run, summary_meta, out_dir)}')
        plot_run(out_dir, run)
        return out_dir


def plot_run(run_dir, run=None):
    """Make the PNG plots for a run folder (from the CSVs unless a Run is given)."""
    try:
        import matplotlib   # noqa: F401
    except ImportError:
        print('matplotlib is not installed, so no plots were made '
              '(pip install matplotlib). CSVs are saved; replot later with: '
              f'python -m ardupilot_fleet.trajectory {run_dir}')
        return
    run = run or read_run(run_dir)
    made = save_run_plots(run, run_dir)
    if not (run.att or run.tgt):
        print('No attitude data in this run, so roll/pitch/yaw plots are empty.')
    if not (run.thr or run.thr_tgt):
        print('No throttle data in this run, so the throttle plot is empty.')
    print(f'Plots saved in {run_dir}: ' + ', '.join(made))


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit('usage: python -m ardupilot_fleet.trajectory <run_dir>')
    plot_run(sys.argv[1])
