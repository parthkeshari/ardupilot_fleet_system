"""ArduPilot SITL and MAVProxy process management."""

import os
import signal
import socket
import subprocess
import sys
import time

from .config import (
    ARDUPILOT_ROOT, BUILD_DIR, DEFAULT_PORT, MAVPROXY, MAVPROXY_PORT, SIM_VEHICLE)

MAVPROXY_PROCESSES = []
SITL_PROCESS = None


def launch_sitl(count, swarm_path, run_dir, wipe, gazebo=False, speedup=None,
                extra_params=None, json_model=False):
    global SITL_PROCESS
    env = os.environ.copy()
    env['PATH'] = f'{ARDUPILOT_ROOT / "venv" / "bin"}{os.pathsep}{env.get("PATH", "")}'
    # ArduPilot's terminal wrapper runs each SITL child through this shell;
    # output is inherited by this controller terminal instead of opening windows.
    env['SITL_RITW_TERMINAL'] = 'bash -c'
    frame = 'gazebo-iris' if gazebo else 'quad'
    cmd = [sys.executable, str(SIM_VEHICLE), '-v', 'ArduCopter', '-f', frame]
    if gazebo or json_model:
        cmd.extend(['--model', 'JSON'])
    # The swarm offsets only become distinct GPS home positions when
    # sim_vehicle.py receives a base location. Match the Gazebo runway origin.
    cmd.extend(['--custom-location', '-35.363262,149.165237,584,0'])
    cmd.extend(['-n', str(count), '--auto-sysid', '--swarm', str(swarm_path),
                '--no-mavproxy', '--no-rebuild', '--no-configure',
                '--use-dir', str(run_dir)])
    if speedup is not None:
        cmd.extend(['--speedup', str(speedup)])
    if extra_params:
        param_file = BUILD_DIR / 'extra_params.parm'
        param_file.parent.mkdir(parents=True, exist_ok=True)
        param_file.write_text(''.join(
            f'{name} {value}\n' for name, value in extra_params.items()),
            encoding='utf-8')
        cmd.extend(['--add-param-file', str(param_file)])
    if wipe:
        cmd.append('--wipe-eeprom')
    print(f'Launching {count} ArduCopter SITL instance(s)...')
    SITL_PROCESS = subprocess.Popen(
        cmd, cwd=ARDUPILOT_ROOT / 'ArduCopter', env=env, start_new_session=True)
    wait_for_sitl_ports(count)
    start_vehicle_mavproxies(count, env)


def wait_for_sitl_ports(count, timeout=None):
    if timeout is None:
        timeout = 60 + 5 * count
    deadline = time.monotonic() + timeout
    pending = set(range(count))
    while pending and time.monotonic() < deadline:
        for index in tuple(pending):
            port = DEFAULT_PORT + 10 * index
            try:
                with socket.create_connection(('127.0.0.1', port), timeout=0.25):
                    pending.remove(index)
                    print(f'SITL {index + 1}: TCP MAVLink ready on {port}.')
            except OSError:
                pass
        if pending:
            time.sleep(0.25)
    if pending:
        missing = ', '.join(str(index + 1) for index in sorted(pending))
        raise TimeoutError(f'SITL TCP MAVLink port did not open for drone(s): {missing}.')


def start_vehicle_mavproxies(count, env):
    """Give each SITL TCP link its own MAVProxy and UDP output socket."""
    # Fewer telemetry messages per drone keeps the controller responsive in big fleets.
    streamrate = 10 if count <= 15 else 4
    for index in range(count):
        tcp_port = DEFAULT_PORT + 10 * index
        udp_port = MAVPROXY_PORT + 10 * index
        cmd = [
            str(MAVPROXY), f'--master=tcp:127.0.0.1:{tcp_port}',
            f'--out=127.0.0.1:{udp_port}', f'--streamrate={streamrate}',
            '--retries=5', '--daemon', '--no-state',
        ]
        process = subprocess.Popen(
            cmd, cwd=ARDUPILOT_ROOT, env=env, start_new_session=True)
        MAVPROXY_PROCESSES.append(process)
        time.sleep(0.25)
        if process.poll() is not None:
            raise RuntimeError(
                f'MAVProxy for drone {index + 1} exited during startup.')
        print(f'Drone {index + 1}: isolated MAVProxy output on UDP {udp_port}.')


def _group_alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False


def stop_process_group(process, name):
    """SIGTERM the whole process group, then SIGKILL whatever is still in it.

    The group, not just the launcher, must be checked: sim_vehicle.py exits
    promptly on SIGTERM but its arducopter children ignore it, so waiting on
    the launcher alone used to leave them running and holding TCP port 5760+.
    """
    if process is None:
        return
    pgid = process.pid          # started with start_new_session, so pgid == pid
    if not _group_alive(pgid):
        return
    try:
        os.killpg(pgid, signal.SIGTERM)
    except ProcessLookupError:
        return
    deadline = time.monotonic() + 5
    while _group_alive(pgid) and time.monotonic() < deadline:
        try:
            process.wait(timeout=0.2)    # also reaps the launcher so it is not a zombie
        except subprocess.TimeoutExpired:
            pass
    if _group_alive(pgid):
        try:
            os.killpg(pgid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    print(f'Stopped {name}.')


def stop_fleet_processes():
    from . import skysim
    stop_process_group(skysim.SKYSIM_PROCESS, 'skysim')
    stop_process_group(skysim.MUJOCO_PROCESS, 'mujoco bridge')
    stop_process_group(skysim.PYBULLET_PROCESS, 'pybullet bridge')
    for index, process in enumerate(MAVPROXY_PROCESSES, 1):
        stop_process_group(process, f'MAVProxy {index}')
    stop_process_group(SITL_PROCESS, 'ArduPilot SITL fleet')


def check_sitl_ports(count):
    """Refuse to connect to stale SITL vehicles from an earlier run."""
    active = []
    for index in range(count):
        port = DEFAULT_PORT + 10 * index
        try:
            with socket.create_connection(('127.0.0.1', port), timeout=0.25):
                active.append(port)
        except OSError:
            pass
    if active:
        raise RuntimeError(
            'SITL TCP ports already have listeners: '
            + ', '.join(map(str, active))
            + '. Land/disarm and close the old ArduPilot SITL windows, then retry.')



def check_leftover_processes():
    """Warn about Gazebo/SITL/MAVProxy left over from an earlier run.

    A stale Gazebo server keeps eating a core and makes the 20-drone startup
    storm much more likely to miss its heartbeat window.
    """
    found = {}
    for name in ('gz sim', 'arducopter', 'mavproxy'):
        result = subprocess.run(
            ['pgrep', '-f', '-c', name], capture_output=True, text=True)
        count = int(result.stdout.strip() or 0)
        # pgrep -f can match this very process tree; ignore a single self-match.
        if count:
            found[name] = count
    if found:
        summary = ', '.join(f'{n} x {name}' for name, n in found.items())
        print(f'WARNING: leftover processes from an earlier run: {summary}. '
              'Close them first or startup may time out.', flush=True)
