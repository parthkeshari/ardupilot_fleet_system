"""Command-line entry point."""

import argparse

from .config import MAX_DRONES, RUN_DIR, SIM_VEHICLE, SWARM_PATH, ARDUPILOT_ROOT
from .fleet import connect_fleet
from .gazebo import create_gazebo_world, launch_gazebo
from .mission import mission
from .planning import collect_spawns, collect_waypoints, write_swarm_file
from .prompts import ask_int
from .sitl import check_sitl_ports, launch_sitl, stop_fleet_processes


def main():
    parser = argparse.ArgumentParser(description='Interactive multi-vehicle ArduCopter SITL mission using MAVLink.')
    parser.add_argument('--count', type=int, help='fleet size; prompts if omitted')
    parser.add_argument('--wipe', action='store_true', help='wipe SITL virtual EEPROM on launch')
    parser.add_argument(
        '--gazebo', action='store_true',
        help='show the Iris fleet in Gazebo Harmonic')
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
    args = parser.parse_args()
    count = args.count or ask_int(
        f'Number of drones (1-{MAX_DRONES}): ', 1, MAX_DRONES)
    if not 1 <= count <= MAX_DRONES:
        parser.error(f'count must be from 1 to {MAX_DRONES}.')
    points = collect_spawns(count)
    route = collect_waypoints()
    swarm_path = SWARM_PATH
    run_dir = RUN_DIR
    if not SIM_VEHICLE.is_file():
        parser.error(
            f'ArduPilot source not found at {ARDUPILOT_ROOT}; set ARDUPILOT_HOME.')
    check_sitl_ports(count)
    write_swarm_file(points, swarm_path)
    if args.gazebo:
        gazebo_world = create_gazebo_world(points, args.step_size, not args.no_lockstep)
        launch_gazebo(gazebo_world, args.headless)
    loop_rate = args.loop_rate
    if loop_rate is None and args.gazebo and args.step_size and 1 / args.step_size < 400:
        # ArduPilot refuses to arm if its loop runs <90% of SCHED_LOOP_RATE, and
        # a larger physics step lowers the frame rate it receives.
        loop_rate = max(r for r in (50, 100, 200, 250, 300, 400)
                        if r <= round(1 / args.step_size))
    extra_params = {}
    if loop_rate:
        extra_params['SCHED_LOOP_RATE'] = loop_rate
        print(f'Setting SCHED_LOOP_RATE={loop_rate} Hz to match the physics step.')
    if args.gazebo:
        # Simulated motors never actually fail, so the thrust-loss check only
        # ever fires as a false positive under heavy fleet load -- and when it
        # does it engages thrust-boost, which degrades a healthy quad and can
        # turn a transient altitude dip into a crash-check disarm. Disable it
        # (FLIGHT_OPTIONS bit 0 = DISABLE_THRUST_LOSS_CHECK) for Gazebo runs.
        extra_params['FLIGHT_OPTIONS'] = 1
        print('Disabling the thrust-loss check (FLIGHT_OPTIONS=1) for Gazebo.')
    extra_params = extra_params or None
    try:
        launch_sitl(count, swarm_path, run_dir, args.wipe, gazebo=args.gazebo,
                    speedup=args.speedup, extra_params=extra_params)
        fleet = connect_fleet(count)
        mission(fleet, points, route, 4.0, args.skip_ins_check)
        print('Mission complete; all vehicles landed and disarmed.')
    finally:
        # Always stop SITL/MAVProxy, even on failure or Ctrl-C, so stale
        # listeners do not block the next run.
        stop_fleet_processes()
    if args.gazebo:
        print('Gazebo is still open; close it when you are done reviewing the flight.')
