"""Command-line entry point."""

import argparse
import time

from .config import MAX_DRONES, RUN_DIR, SIM_VEHICLE, SWARM_PATH, ARDUPILOT_ROOT
from .fleet import connect_fleet
from .gazebo import create_gazebo_world, launch_gazebo
from .mission import mission
from .planning import collect_spawns, collect_waypoints, write_swarm_file
from .prompts import ask_int
from .ghost import launch_ghost, stop_ghost
from .run_summary import simulator_info
from .skysim import (
    MUJOCO_PARAMS, PYBULLET_PARAMS, SKYSIM_PARAMS, launch_mujoco, launch_pybullet, launch_skysim)
from .live_plot import launch as launch_live_plot
from .trajectory import TrajectoryRecorder
from .sitl import check_leftover_processes, check_sitl_ports, launch_sitl, stop_fleet_processes

MISSION_ALTITUDE = 4.0


def main():
    parser = argparse.ArgumentParser(description='Interactive multi-vehicle ArduCopter SITL mission using MAVLink.')
    parser.add_argument('--count', type=int, help='fleet size; prompts if omitted')
    parser.add_argument('--wipe', action='store_true', help='wipe SITL virtual EEPROM on launch')
    parser.add_argument(
        '--gazebo', action='store_true',
        help='show the Iris fleet in Gazebo Harmonic')
    parser.add_argument(
        '--skysim', action='store_true',
        help='use the skysim physics server instead of Gazebo (many-drone worlds)')
    parser.add_argument(
        '--mujoco', action='store_true',
        help='use the built-in MuJoCo physics bridge (opens a MuJoCo window unless --headless)')
    parser.add_argument(
        '--pybullet', action='store_true',
        help='use the built-in PyBullet physics bridge (same vehicle as --mujoco; '
             'opens a PyBullet window unless --headless)')
    parser.add_argument(
        '--no-summary', action='store_true',
        help='do not write run_summary.json (simulator, settings and comparison '
             'metrics) into the run folder')
    parser.add_argument(
        '--ghost', action='store_true',
        help='with --skysim: open a display-only 3D Gazebo window that mirrors the fleet')
    parser.add_argument(
        '--light', action='store_true',
        help='Gazebo only: cheaper drone collision model (four foot spheres '
             'instead of meshes). Roughly doubles the real-time factor at 20 drones.')
    parser.add_argument(
        '--headless', action='store_true',
        help='run the Gazebo server without the GUI (much cheaper for large fleets)')
    parser.add_argument(
        '--step-size', type=float, default=None,
        help='Gazebo physics step in seconds (default 0.001; larger is faster '
             'but less accurate)')
    parser.add_argument(
        '--skip-ins-check', action='store_true',
        help='skip ArduPilot\'s accel-consistency arming check (simulation only); '
             'avoids long arming waits when the simulator lags')
    parser.add_argument(
        '--no-lockstep', action='store_true',
        help='do not make Gazebo wait for each ArduPilot reply every physics step; '
             'removes the per-drone slowdown but timing is less deterministic')
    parser.add_argument(
        '--speedup', type=int, default=None,
        help='SITL simulation speedup passed to sim_vehicle.py (default 1)')
    parser.add_argument(
        '--loop-rate', type=int, default=None, choices=(50, 100, 200, 250, 300, 400),
        help='ArduCopter SCHED_LOOP_RATE; chosen automatically from --step-size '
             'so the main loop is not slower than the physics frame rate')
    parser.add_argument(
        '--no-live-plot', action='store_true',
        help='do not open the live 3D trajectory / heading window during the mission')
    args = parser.parse_args()
    if args.skysim and args.gazebo:
        parser.error('--skysim and --gazebo are mutually exclusive.')
    if sum((args.gazebo, args.skysim, args.mujoco, args.pybullet)) > 1:
        parser.error('--gazebo, --skysim, --mujoco and --pybullet are mutually exclusive.')
    if args.ghost and not args.skysim:
        parser.error('--ghost needs --skysim.')
    count = args.count or ask_int(
        f'Number of drones (1-{MAX_DRONES}): ', 1, MAX_DRONES)
    if not 1 <= count <= MAX_DRONES:
        parser.error(f'count must be from 1 to {MAX_DRONES}.')
    points = collect_spawns(count)
    route = collect_waypoints(points)
    swarm_path = SWARM_PATH
    run_dir = RUN_DIR
    if not SIM_VEHICLE.is_file():
        parser.error(
            f'ArduPilot source not found at {ARDUPILOT_ROOT}; set ARDUPILOT_HOME.')
    check_leftover_processes()
    check_sitl_ports(count)
    if args.skysim:
        # skysim reports each drone's position from the world origin and ArduPilot
        # adds its own home to it, so giving both the grid offset would count it
        # twice. Every SITL shares one home; skysim alone lays out the grid.
        write_swarm_file([(0.0, 0.0, 0.0, heading) for _n, _e, _a, heading in points],
                         swarm_path)
    else:
        write_swarm_file(points, swarm_path)
    if args.gazebo:
        gazebo_world = create_gazebo_world(points, args.step_size, not args.no_lockstep,
                                         light=args.light)
        launch_gazebo(gazebo_world, args.headless)
    if args.mujoco:
        launch_mujoco(count, points, gui=not args.headless)
    if args.pybullet:
        launch_pybullet(count, points, gui=not args.headless)
    if args.skysim:
        launch_skysim(count, points)
        if args.ghost:
            launch_ghost(points)
    loop_rate = args.loop_rate
    if loop_rate is None and args.gazebo and args.step_size and 1 / args.step_size < 400:
        # ArduPilot refuses to arm if its loop runs <90% of SCHED_LOOP_RATE, and
        # a larger physics step lowers the frame rate it receives.
        loop_rate = max(r for r in (50, 100, 200, 250, 300, 400)
                        if r <= round(1 / args.step_size))
    extra_params = dict(SKYSIM_PARAMS) if args.skysim else dict(MUJOCO_PARAMS) if args.mujoco else dict(PYBULLET_PARAMS) if args.pybullet else {}
    if loop_rate:
        extra_params['SCHED_LOOP_RATE'] = loop_rate
        print(f'Setting SCHED_LOOP_RATE={loop_rate} Hz to match the physics step.')
    if args.gazebo or args.skysim or args.mujoco or args.pybullet:
        # Simulated motors never actually fail, so the thrust-loss check only
        # ever fires as a false positive under heavy fleet load -- and when it
        # does it engages thrust-boost, which degrades a healthy quad and can
        # turn a transient altitude dip into a crash-check disarm. Disable it
        # (FLIGHT_OPTIONS bit 0 = DISABLE_THRUST_LOSS_CHECK) for Gazebo runs.
        extra_params['FLIGHT_OPTIONS'] = 1
        print('Disabling the thrust-loss check (FLIGHT_OPTIONS=1) for Gazebo.')
    extra_params = extra_params or None
    simulator = next((n for n in ('gazebo', 'skysim', 'mujoco', 'pybullet') if getattr(args, n)), 'sitl-only')
    # Physics step: json bridges follow SIM_RATE_HZ; Gazebo uses --step-size (default 0.001).
    sim_rate = (extra_params or {}).get('SIM_RATE_HZ')
    physics_step = (args.step_size or 0.001) if args.gazebo else (1 / sim_rate if sim_rate else None)
    recorder = None
    status = 'failed'
    started = time.monotonic()
    try:
        launch_sitl(count, swarm_path, run_dir, args.wipe, gazebo=args.gazebo, json_model=args.skysim or args.mujoco or args.pybullet,
                    speedup=args.speedup, extra_params=extra_params)
        fleet = connect_fleet(count)
        recorder = TrajectoryRecorder(fleet)
        if not args.no_live_plot:
            try:
                launch_live_plot(recorder.start_live())
            except Exception as error:   # the live view is optional
                print(f'Live plot unavailable: {error}')
        started = time.monotonic()      # wall time of the flight itself, not SITL startup
        mission(fleet, points, route, MISSION_ALTITUDE, args.skip_ins_check)
        print('Mission complete; all vehicles landed and disarmed.')
        status = 'ok'
    finally:
        # Always stop SITL/MAVProxy, even on failure or Ctrl-C, so stale
        # listeners do not block the next run.
        stop_fleet_processes()
        stop_ghost()
        if recorder is not None:
            try:
                recorder.save(summary_meta=None if args.no_summary else {
                    'simulator': simulator_info(simulator, physics_step),
                    'count': count, 'route': route, 'points': points,
                    'target_alt': MISSION_ALTITUDE, 'args': vars(args),
                    'params': extra_params, 'status': status,
                    'wall_s': time.monotonic() - started})
            except Exception as error:   # never hide the mission's own error
                print(f'Could not save trajectory data: {error}')
    if args.gazebo:
        print('Gazebo is still open; close it when you are done reviewing the flight.')
