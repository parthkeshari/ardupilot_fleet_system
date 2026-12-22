"""Live plot window that follows a running mission.

Shows six plots: XY path, altitude (Z), and roll / pitch / yaw / throttle with the
actual (solid) and desired (dashed) values against time.

The mission process streams samples into <run_dir>/live.log (see
TrajectoryRecorder.start_live); this separate process tails that file, so the
plot can never slow down or block the flight loop.

Started automatically by run_fleet_mission.py (disable with --no-live-plot).
Manual use:  python -m ardupilot_fleet.live_plot build/trajectories/<run>/live.log
"""

import os
import sys
import time
from pathlib import Path

from .plotting import FleetData, colour_for, draw_all


class LivePlot:
    def __init__(self, path, plt):
        self.plt = plt
        self.path = Path(path)
        self.offset = 0
        self.finished = False
        self.data = FleetData()
        self.fig = plt.figure(figsize=(16, 10))
        grid = self.fig.add_gridspec(3, 3, height_ratios=[1.3, 1, 1])
        self.axes = {
            'xy': self.fig.add_subplot(grid[0, 0:2]),
            'z': self.fig.add_subplot(grid[0, 2]),
            'roll': self.fig.add_subplot(grid[1, 0]),
            'pitch': self.fig.add_subplot(grid[1, 1]),
            'yaw': self.fig.add_subplot(grid[1, 2]),
            'throttle': self.fig.add_subplot(grid[2, :]),
        }

    def colours(self, sid):
        return colour_for(self.plt, sid, max(len(self.data.pos), 1))

    # -- data in ----------------------------------------------------------
    def poll(self):
        """Read any complete new lines from the log."""
        try:
            with open(self.path, 'rb') as f:
                f.seek(self.offset)
                chunk = f.read()
        except FileNotFoundError:
            return
        end = chunk.rfind(b'\n')
        if end < 0:
            return
        self.offset += end + 1
        for line in chunk[:end].decode('ascii', 'replace').split('\n'):
            parts = line.split(',')
            try:
                if line == 'end':
                    self.finished = True
                elif parts[0] == 'p' and len(parts) == 6:
                    self.data.add_position(int(parts[1]), *map(float, parts[2:]))
                elif parts[0] == 'a' and len(parts) == 6:
                    self.data.add_attitude(int(parts[1]), *map(float, parts[2:]))
                elif parts[0] == 'd' and len(parts) == 6:
                    self.data.add_target(int(parts[1]), *map(float, parts[2:]))
                elif parts[0] == 'v' and len(parts) == 4:
                    self.data.add_throttle(int(parts[1]), *map(float, parts[2:]))
                elif parts[0] == 'u' and len(parts) == 4:
                    self.data.add_throttle_target(int(parts[1]), *map(float, parts[2:]))
            except ValueError:
                continue    # skip a damaged line

    # -- drawing ----------------------------------------------------------
    def draw(self):
        if self.data.empty():
            return
        draw_all(self.axes, self.data.local(), self.colours)
        state = 'finished' if self.finished else 'live'
        self.fig.suptitle(f'Fleet telemetry ({state})')
        self.fig.tight_layout(rect=(0, 0, 1, 0.95))


def launch(path):
    """Start the live window as a separate process; return it, or None if no display."""
    import subprocess
    from .config import PROJECT_ROOT
    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        print('Live plot skipped: no display. Replot afterwards from the saved CSVs.')
        return None
    process = subprocess.Popen(
        [sys.executable, '-m', 'ardupilot_fleet.live_plot', str(path)],
        cwd=PROJECT_ROOT, start_new_session=True,
        env={**os.environ, 'PYTHONPATH': str(PROJECT_ROOT / 'src')})
    time.sleep(0.5)
    if process.poll() is not None:
        print('Live plot window failed to start; the run continues without it.')
        return None
    print(f'Live plot window opened (reading {path}).')
    return process


def main(path):
    import matplotlib
    matplotlib.use(os.environ.get('LIVE_PLOT_BACKEND', 'TkAgg'))
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    plot = LivePlot(path, plt)

    def update(_frame):
        plot.poll()
        plot.draw()

    plot.animation = FuncAnimation(plot.fig, update, interval=1000, cache_frame_data=False)
    plt.show()


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit('usage: python -m ardupilot_fleet.live_plot <run_dir>/live.log')
    main(sys.argv[1])
