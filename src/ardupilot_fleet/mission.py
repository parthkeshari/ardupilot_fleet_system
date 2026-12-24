"""Fleet mission sequence."""

import math
import time

from pymavlink import mavutil

from . import patterns
from .control import (
    arm_fleet, follow_pattern, follow_wave, mode, move_fleet, poll_all, set_param_fleet, wait_altitude,
    wait_ekf_ready, wait_gps_ready)


def mission(fleet, points, route, altitude, skip_ins_check=False, pattern=None):
    wait_gps_ready(fleet)
    wait_ekf_ready(fleet)
    # Verify SITL assigned distinct GPS homes before arming. Gazebo model poses
    # alone are not enough: Guided waypoints use these GPS coordinates.
    homes = []
    poll_all(fleet)
    for index, connection in enumerate(fleet, 1):
        msg = connection.last.get('GLOBAL_POSITION_INT')
        if msg is None:
            raise TimeoutError(f'Drone {index}: no GPS position before arming.')
        homes.append((msg.lat / 1e7, msg.lon / 1e7))
        print(f'Drone {index} GPS home: lat={homes[-1][0]:.7f}, '
              f'lon={homes[-1][1]:.7f}.')
    for i, home_a in enumerate(homes):
        for j in range(i + 1, len(homes)):
            home_b = homes[j]
            north = (home_b[0] - home_a[0]) * 111319.5
            east = ((home_b[1] - home_a[1]) * 111319.5
                    * math.cos(math.radians(home_a[0])))
            separation = math.hypot(north, east)
            if separation < 1.0:
                raise RuntimeError(
                    f'Drones {i + 1} and {j + 1} have GPS homes only '
                    f'{separation:.2f} m apart. Refusing to arm; check spawn '
                    'offsets and the SITL base location.')
    print('GPS home positions are distinct; arming is allowed.')
    if skip_ins_check:
        # INS = bit 4. The stock check needs 10 s of continuously consistent
        # accelerometers, which a lagging simulator keeps resetting.
        print('Skipping the INS (accel consistency) arming check.')
        set_param_fleet(fleet, 'ARMING_SKIPCHK', 16)
    arm_fleet(fleet)
    for connection in fleet:
        connection.mav.command_long_send(
            connection.target_system, connection.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, altitude)
    wait_altitude(fleet, altitude)
    print(f'All drones reached {altitude:.1f} m; hovering 3 s.')
    time.sleep(3)

    # Each route leg is relative to the initial position and drone's initial heading.
    for index, (fwd, right) in enumerate(route, 1):
        print(f'Flying waypoint {index}/{len(route)}: forward {fwd:.1f} m, right {right:.1f} m.')
        move_fleet(fleet, homes, [p[3] for p in points], (fwd, right), altitude)
        print('Waypoint reached; hovering 3 s.')
        time.sleep(3)

    if isinstance(pattern, patterns.Wave):
        print(f'Flying {pattern.describe}: crest ripples drone 1 -> {pattern.count}, '
              f'{pattern.lag:g} s between neighbours.')
        horiz, vert = follow_wave(fleet, homes, [p[3] for p in points],
                                  pattern, altitude)
        print(f'Wave finished; worst line deviation {horiz:.1f} m, '
              f'worst height error {vert:.1f} m.')
        route = route or [(0, 0)]
    elif pattern is not None:
        print(f'Flying {pattern.describe} (~{pattern.length:.0f} m).')
        worst = follow_pattern(fleet, homes, [p[3] for p in points], pattern, altitude)
        print(f'Pattern finished; worst tracking error {worst:.1f} m.')
        route = route or [(0, 0)]
    if route:
        print('Returning to home positions.')
        move_fleet(fleet, homes, [p[3] for p in points], (0, 0), altitude)
    print('Requesting LAND for the full fleet.')
    for connection in fleet:
        mode(connection, 'LAND')
    deadline = time.monotonic() + 90
    still_armed = set(range(len(fleet)))
    while still_armed and time.monotonic() < deadline:
        poll_all(fleet)
        for index in tuple(still_armed):
            if fleet[index].last.get('HEARTBEAT') is not None \
                    and not fleet[index].armed:
                still_armed.remove(index)
                print(f'Drone {index + 1} landed and disarmed.')
        time.sleep(0.1)
    if still_armed:
        raise TimeoutError(
            'LAND was requested, but drones still appear armed: '
            + ', '.join(str(index + 1) for index in sorted(still_armed)))
