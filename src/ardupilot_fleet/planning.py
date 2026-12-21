"""Collect spawn layout and waypoint route from the user."""

import math
import random

from .prompts import ask_float, ask_int


def collect_spawns(count):
    mode = input('Spawn layout [auto/manual]: ').strip().lower()
    while mode not in ('auto', 'manual'):
        mode = input('Choose auto or manual: ').strip().lower()
    if mode == 'auto':
        heading = random.SystemRandom().uniform(0, 360)
        columns = math.ceil(math.sqrt(count))
        points = []
        angle = math.radians(heading)
        for index in range(count):
            row, col = divmod(index, columns)
            east, north = col * 2.0, row * 2.0
            # Rotate the 2 m grid by the shared random heading.
            n = north * math.cos(angle) - east * math.sin(angle)
            e = north * math.sin(angle) + east * math.cos(angle)
            points.append((n, e, 0.0, heading))
        print(f'Created a 2 m grid with random heading {heading:.1f} degrees.')
        return points

    points = []
    print('Manual spawn offsets are north/forward and east/right from launch origin.')
    for index in range(1, count + 1):
        n = ask_float(f'Drone {index} forward/north offset in metres: ', -100, 100)
        e = ask_float(f'Drone {index} right/east offset in metres: ', -100, 100)
        alt = ask_float(f'Drone {index} spawn altitude in metres: ', 0, 50)
        heading = ask_float(f'Drone {index} heading in degrees (0=north): ', 0, 359.9)
        if any(math.hypot(n - p[0], e - p[1]) < 2 for p in points):
            print('That spawn is within 2 m of another drone; re-enter it.')
            # Re-prompt this drone without accepting overlapping coordinates.
            while True:
                n = ask_float(f'Drone {index} forward/north offset in metres: ', -100, 100)
                e = ask_float(f'Drone {index} right/east offset in metres: ', -100, 100)
                alt = ask_float(f'Drone {index} spawn altitude in metres: ', 0, 50)
                heading = ask_float(f'Drone {index} heading in degrees (0=north): ', 0, 359.9)
                if all(math.hypot(n-p[0], e-p[1]) >= 2 for p in points):
                    break
                print('That spawn is within 2 m of another drone; try again.')
        points.append((n, e, alt, heading))
    return points


def collect_waypoints(spawns=()):
    mode = input('Waypoint entry [map/type] (default map): ').strip().lower() or 'map'
    while mode not in ('map', 'type'):
        mode = input('Choose map or type: ').strip().lower()
    if mode == 'map':
        try:
            from .waypoint_map import pick_waypoints
            route = pick_waypoints(spawns)
        except RuntimeError as exc:
            print(f'Map unavailable: {exc}. Falling back to typed entry.')
        else:
            if route:
                for i, (fwd, right) in enumerate(route, 1):
                    print(f'Waypoint {i}: {fwd:.1f} m forward, {right:.1f} m right; hover 3 s.')
                return route
            print('No waypoints chosen on the map; using typed entry.')
    return _collect_typed_waypoints()


def _collect_typed_waypoints():
    count = ask_int('Number of waypoints (1-20): ', 1, 20)
    move = {'forward': (1, 0), 'back': (-1, 0), 'right': (0, 1), 'left': (0, -1)}
    fwd = right = 0.0
    route = []
    for i in range(1, count + 1):
        direction = input(f'Waypoint {i} direction (forward/back/right/left): ').strip().lower()
        while direction not in move:
            direction = input('Choose forward, back, right, or left: ').strip().lower()
        distance = ask_float('Distance in metres: ', 0.01, 30)
        df, dr = move[direction]
        fwd, right = fwd + df * distance, right + dr * distance
        if math.hypot(fwd, right) > 30:
            raise ValueError('Route waypoint exceeds the 30 m home-relative limit.')
        route.append((fwd, right))
        print(f'Waypoint {i}: {fwd:.1f} m forward, {right:.1f} m right; hover 3 s.')
    return route


def write_swarm_file(points, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(''.join(
        # sim_vehicle.py passes these as gps_offset(lat, lon, east, north).
        f'{i}={e:.3f},{n:.3f},{alt:.3f},{heading:.3f}\n'
        for i, (n, e, alt, heading) in enumerate(points)
    ), encoding='utf-8')
