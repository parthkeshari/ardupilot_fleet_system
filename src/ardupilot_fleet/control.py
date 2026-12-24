"""Low-level vehicle control and readiness waits."""

import math
import time

from pymavlink import mavutil

from . import patterns


ALTITUDE_TOLERANCE = 1.0  # metres; hover altitude wobbles more in Gazebo


def scaled_timeout(base, count, per_drone=10):
    """Slow simulators take longer to settle as the fleet grows."""
    return base + per_drone * count


def mode(connection, name):
    modes = connection.mode_mapping()
    if name not in modes:
        raise RuntimeError(f'ArduPilot does not advertise mode {name}.')
    connection.set_mode(modes[name])


def send_position(connection, lat, lon, altitude):
    connection.mav.set_position_target_global_int_send(
        int(time.monotonic() * 1000) & 0xffffffff,
        connection.target_system, connection.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0x0DF8, int(lat * 1e7), int(lon * 1e7), float(altitude),
        0, 0, 0, 0, 0, 0, 0, 0)


def poll_all(fleet):
    for connection in fleet:
        connection.poll()


def wait_until(fleet, ready, timeout, label, describe=None):
    """Poll all vehicles until ready(connection) holds for each; report as they pass."""
    deadline = time.monotonic() + timeout
    done = set()
    while len(done) < len(fleet) and time.monotonic() < deadline:
        poll_all(fleet)
        for index, connection in enumerate(fleet):
            if index not in done and ready(connection):
                done.add(index)
                if describe:
                    print(f'Drone {index + 1}: {describe}.')
        if len(done) < len(fleet):
            time.sleep(0.05)
    if len(done) != len(fleet):
        missing = ', '.join(str(i + 1) for i in range(len(fleet)) if i not in done)
        raise TimeoutError(f'{label} not ready for drone(s): {missing}.')


def wait_altitude(fleet, target, timeout=None):
    if timeout is None:
        timeout = scaled_timeout(60, len(fleet))

    def reached(connection):
        msg = connection.last.get('GLOBAL_POSITION_INT')
        return msg is not None and abs(msg.relative_alt / 1000.0 - target) <= 0.6
    wait_until(fleet, reached, timeout, f'{target:.1f} m altitude')


def wait_gps_ready(fleet, timeout=None):
    """Wait for a 3D GPS fix on every simulated vehicle before arming."""
    if timeout is None:
        timeout = scaled_timeout(90, len(fleet))
    wait_until(
        fleet,
        lambda c: c.last.get('GPS_RAW_INT') is not None
        and c.last['GPS_RAW_INT'].fix_type >= 3,
        timeout, 'GPS fix', '3D fix ready')


def wait_ekf_ready(fleet, timeout=None):
    """Wait for attitude and absolute local position estimates before arming."""
    if timeout is None:
        timeout = scaled_timeout(60, len(fleet))
    required = 1 | 16 | 32  # attitude, absolute horizontal position, vertical position
    wait_until(
        fleet,
        lambda c: c.last.get('EKF_STATUS_REPORT') is not None
        and c.last['EKF_STATUS_REPORT'].flags & required == required,
        timeout, 'Estimator', 'estimator ready')


def set_param_fleet(fleet, name, value, timeout=20):
    """Set a parameter on every vehicle and wait for the echoed PARAM_VALUE."""
    for connection in fleet:
        connection.take_events()
        connection.set_param(name, value)

    def confirmed(connection):
        for event in connection.take_events():
            if event.get_type() == 'PARAM_VALUE' and event.param_id == name \
                    and int(event.param_value) == int(value):
                return True
        return False
    wait_until(fleet, confirmed, timeout, f'{name}={value}')


def arm_fleet(fleet, timeout=None):
    """Request arming and wait until all vehicles confirm it in heartbeat."""
    if timeout is None:
        timeout = scaled_timeout(60, len(fleet))
    for connection in fleet:
        mode(connection, 'GUIDED')
    armed = set()
    sent = 0.0
    reported = {}  # last distinct failure text per drone, to avoid log spam
    deadline = time.monotonic() + timeout
    while len(armed) < len(fleet) and time.monotonic() < deadline:
        now = time.monotonic()
        if now - sent >= 1.0:
            for index, connection in enumerate(fleet):
                if index not in armed:
                    connection.arducopter_arm()
            sent = now
        poll_all(fleet)
        for index, connection in enumerate(fleet):
            if index in armed:
                continue
            for event in connection.take_events():
                if event.get_type() == 'STATUSTEXT' and reported.get(index) != event.text:
                    reported[index] = event.text
                    print(f'Drone {index + 1}: {event.text}')
            if connection.armed:
                armed.add(index)
                print(f'Drone {index + 1}: armed.')
        time.sleep(0.05)
    if len(armed) != len(fleet):
        missing = ', '.join(str(i + 1) for i in range(len(fleet)) if i not in armed)
        for index in armed:
            fleet[index].arducopter_disarm()
        raise TimeoutError(f'Arming not confirmed for drone(s): {missing}.')


def _to_latlon(home, heading, fwd, right):
    angle = math.radians(heading)
    north = fwd * math.cos(angle) - right * math.sin(angle)
    east = fwd * math.sin(angle) + right * math.cos(angle)
    return (home[0] + north / 111319.5,
            home[1] + east / (111319.5 * math.cos(math.radians(home[0])))), (north, east)


def follow_pattern(fleet, homes, headings, pattern, altitude, period=0.1):
    """Stream a continuous path to every drone; return worst tracking error (m).

    Sends position + velocity feed-forward at 1/period Hz. All drones fly the
    same pattern in their own home/heading frame, so the fleet shape is kept.
    """
    # Position + velocity used; accel, yaw and yaw-rate ignored.
    type_mask = 0x0DC0
    total = patterns.duration(pattern)
    targets = []
    start = time.monotonic()
    worst = 0.0
    next_send = 0.0
    while True:
        t = time.monotonic() - start
        if t >= total:
            break
        if t >= next_send:
            u, du_dt = patterns.phase_at(pattern, t)
            u = min(u, pattern.u_end)
            fwd, right, dfwd, dright = pattern.shape(u)
            fwd_v, right_v = dfwd * du_dt, dright * du_dt
            targets = []
            for connection, home, heading in zip(fleet, homes, headings):
                (lat, lon), _ = _to_latlon(home, heading, fwd, right)
                angle = math.radians(heading)
                v_n = fwd_v * math.cos(angle) - right_v * math.sin(angle)
                v_e = fwd_v * math.sin(angle) + right_v * math.cos(angle)
                targets.append((lat, lon))
                connection.mav.set_position_target_global_int_send(
                    int(time.monotonic() * 1000) & 0xffffffff,
                    connection.target_system, connection.target_component,
                    mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                    type_mask, int(lat * 1e7), int(lon * 1e7), float(altitude),
                    v_n, v_e, 0, 0, 0, 0, 0, 0)
            next_send += period
        poll_all(fleet)
        for connection, (lat, lon) in zip(fleet, targets):
            msg = connection.last.get('GLOBAL_POSITION_INT')
            if msg is not None:
                d_n = (lat - msg.lat / 1e7) * 111319.5
                d_e = (lon - msg.lon / 1e7) * 111319.5 * math.cos(math.radians(lat))
                worst = max(worst, math.hypot(d_n, d_e))
        time.sleep(0.02)
    return worst


def follow_wave(fleet, homes, headings, wave, altitude, period=0.1):
    """Hold the line at home and ripple the altitude down it; return worst (horiz, vert) error.

    One shared clock drives every drone, so the delay between neighbours is
    exactly wave.lag. Horizontal targets never change, which keeps the line.
    """
    type_mask = 0x0DC0  # position + velocity; accel, yaw, yaw rate ignored
    total = patterns.wave_duration(wave)
    stations = [(_to_latlon(h, hd, 0, 0))[0] for h, hd in zip(homes, headings)]
    targets = []
    worst_h = worst_v = 0.0
    start = time.monotonic()
    next_send = 0.0
    while True:
        t = time.monotonic() - start
        if t >= total:
            break
        if t >= next_send:
            targets = []
            for index, (connection, (lat, lon)) in enumerate(zip(fleet, stations)):
                up, climb = patterns.wave_height(wave, index, t)
                targets.append((lat, lon, altitude + up))
                # NED frame: positive vz is down.
                connection.mav.set_position_target_global_int_send(
                    int(time.monotonic() * 1000) & 0xffffffff,
                    connection.target_system, connection.target_component,
                    mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                    type_mask, int(lat * 1e7), int(lon * 1e7), float(altitude + up),
                    0, 0, -climb, 0, 0, 0, 0, 0)
            next_send += period
        poll_all(fleet)
        for connection, (lat, lon, alt) in zip(fleet, targets):
            msg = connection.last.get('GLOBAL_POSITION_INT')
            if msg is not None:
                d_n = (lat - msg.lat / 1e7) * 111319.5
                d_e = (lon - msg.lon / 1e7) * 111319.5 * math.cos(math.radians(lat))
                worst_h = max(worst_h, math.hypot(d_n, d_e))
                worst_v = max(worst_v, abs(msg.relative_alt / 1000.0 - alt))
        time.sleep(0.02)
    return worst_h, worst_v


def move_fleet(fleet, homes, headings, offset_ned, altitude, timeout=None):
    if timeout is None:
        timeout = scaled_timeout(90, len(fleet))
    fwd, right = offset_ned
    destinations = []
    for home, heading in zip(homes, headings):
        angle = math.radians(heading)
        north = fwd * math.cos(angle) - right * math.sin(angle)
        east = fwd * math.sin(angle) + right * math.cos(angle)
        lat = home[0] + north / 111319.5
        lon = home[1] + east / (111319.5 * math.cos(math.radians(home[0])))
        destinations.append((lat, lon))
    for connection, (lat, lon) in zip(fleet, destinations):
        send_position(connection, lat, lon, altitude)
    deadline = time.monotonic() + timeout
    last_send = 0.0
    worst = {}
    while time.monotonic() < deadline:
        all_reached = True
        now = time.monotonic()
        if now - last_send > 1.0:
            for connection, (lat, lon) in zip(fleet, destinations):
                send_position(connection, lat, lon, altitude)
            last_send = now
        poll_all(fleet)
        worst = {}
        for index, (connection, (lat, lon)) in enumerate(zip(fleet, destinations)):
            msg = connection.last.get('GLOBAL_POSITION_INT')
            if msg is None:
                all_reached = False
                worst[index + 1] = 'no position'
                continue
            d_n = (lat - msg.lat / 1e7) * 111319.5
            d_e = (lon - msg.lon / 1e7) * 111319.5 * math.cos(math.radians(lat))
            horizontal = math.hypot(d_n, d_e)
            vertical = msg.relative_alt / 1000.0 - altitude
            if horizontal > 1.0 or abs(vertical) > ALTITUDE_TOLERANCE:
                all_reached = False
                worst[index + 1] = f'{horizontal:.1f} m away, {vertical:+.1f} m altitude'
        if all_reached:
            return
        time.sleep(0.05)
    detail = '; '.join(f'drone {i}: {t}' for i, t in sorted(worst.items())[:8])
    raise TimeoutError(
        f'Fleet did not reach the waypoint before timeout. Not there: {detail}')
