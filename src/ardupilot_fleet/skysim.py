"""Optional physics backend: skysim instead of Gazebo.

skysim (github.com/ID-Robots/skysim) is a headless C++ server that speaks the
same ArduPilot JSON protocol as the Gazebo plugin (UDP 9002 + 10*I), so the
SITL, MAVProxy and MAVLink layers here are unchanged. Only the thing answering
on the FDM ports differs.
"""

import os
import subprocess
import time

from .config import BUILD_DIR, PROJECT_ROOT
from .viewer import start_viewer

SKYSIM_BIN = os.environ.get(
    'SKYSIM_BIN', os.path.expanduser('~/skysim_try/build/skysim'))
SKYSIM_PROCESS = None
# skysim's own pairing: 800 Hz sim rate and an X-frame quad. See its
# tools/harness/params/skysim.parm for why both lines are needed.
SKYSIM_DT = 0.00125
SKYSIM_PARAMS = {'SIM_RATE_HZ': 800, 'FRAME_TYPE': 1}


def write_spawn_offsets(points, path):
    """One 'north,east' line per drone, so skysim spawns the same grid the
    ArduPilot swarm file uses for GPS homes."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(''.join(f'{n:.3f},{e:.3f}\n' for n, e, _alt, _hdg in points),
                    encoding='utf-8')
    return path


def launch_skysim(count, points, api_port=8642, extra_args=None):
    global SKYSIM_PROCESS
    if not os.path.isfile(SKYSIM_BIN):
        raise RuntimeError(f'skysim binary not found at {SKYSIM_BIN}; set SKYSIM_BIN.')
    cmd = [SKYSIM_BIN, '--vehicles', str(count), '--base-instance', '0',
           '--dt', str(SKYSIM_DT), '--time-mode', 'interactive',
           '--spawn-offsets', str(write_spawn_offsets(points, BUILD_DIR / 'skysim_offsets.txt')),
           '--api-port', str(api_port)]
    cmd.extend(extra_args or [])
    print(f'Starting skysim for {count} vehicle(s).')
    SKYSIM_PROCESS = subprocess.Popen(
        cmd, cwd=PROJECT_ROOT, start_new_session=True)
    time.sleep(2)
    if SKYSIM_PROCESS.poll() is not None:
        raise RuntimeError('skysim exited while starting; check its output.')
    try:
        print(f'Live viewer: {start_viewer(skysim_port=api_port)}  (open in a browser)')
    except OSError as error:
        print(f'Viewer not started: {error}')
    return SKYSIM_PROCESS


MUJOCO_PROCESS = None
MUJOCO_PARAMS = {'SIM_RATE_HZ': 400, 'SCHED_LOOP_RATE': 400}


def launch_mujoco(count, points=None, gui=False):
    """Start the MuJoCo bridge (src/ardupilot_fleet/mujoco_bridge.py)."""
    import sys
    global MUJOCO_PROCESS
    print(f'Starting MuJoCo bridge for {count} vehicle(s).')
    cmd = [sys.executable, '-m', 'ardupilot_fleet.mujoco_bridge', '--count', str(count)]
    if gui:
        cmd.append('--gui')
        if points:
            cmd += ['--offsets', str(write_spawn_offsets(points, BUILD_DIR / 'mujoco_offsets.txt'))]
    MUJOCO_PROCESS = subprocess.Popen(
        cmd,
        cwd=PROJECT_ROOT, start_new_session=True,
        env={**os.environ, 'PYTHONPATH': str(PROJECT_ROOT / 'src')})
    time.sleep(3 if gui else 1)
    if MUJOCO_PROCESS.poll() is not None:
        raise RuntimeError('MuJoCo bridge exited while starting.')
    return MUJOCO_PROCESS


PYBULLET_PROCESS = None
PYBULLET_PARAMS = MUJOCO_PARAMS     # same vehicle and rates, so runs are comparable


def launch_pybullet(count, points=None, gui=False):
    """Start the PyBullet bridge (src/ardupilot_fleet/pybullet_bridge.py)."""
    import sys
    global PYBULLET_PROCESS
    print(f'Starting PyBullet bridge for {count} vehicle(s).')
    cmd = [sys.executable, '-m', 'ardupilot_fleet.pybullet_bridge', '--count', str(count)]
    if gui:
        cmd.append('--gui')
        if points:
            cmd += ['--offsets', str(write_spawn_offsets(points, BUILD_DIR / 'pybullet_offsets.txt'))]
    PYBULLET_PROCESS = subprocess.Popen(
        cmd,
        cwd=PROJECT_ROOT, start_new_session=True,
        env={**os.environ, 'PYTHONPATH': str(PROJECT_ROOT / 'src')})
    time.sleep(3 if gui else 1)
    if PYBULLET_PROCESS.poll() is not None:
        raise RuntimeError('PyBullet bridge exited while starting.')
    return PYBULLET_PROCESS
