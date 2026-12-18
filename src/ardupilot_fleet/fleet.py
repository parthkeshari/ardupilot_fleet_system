"""Connect to every vehicle in the fleet."""

import time

from pymavlink import mavutil

from .config import MAVPROXY_PORT
from .connection import VehicleConnection


def connect_fleet(count, timeout=None):
    """Open every MAVProxy output at once and wait for all heartbeats together."""
    if timeout is None:
        timeout = 180 + 5 * count
    links = {}
    for index in range(count):
        port = MAVPROXY_PORT + 10 * index
        links[index] = mavutil.mavlink_connection(
            f'udpin:0.0.0.0:{port}', source_system=255, autoreconnect=True)
    print(f'Waiting for {count} heartbeat(s) in parallel (up to {timeout} s)...')
    by_system_id = {}
    pending = set(range(count))
    start = time.monotonic()
    deadline = start + timeout
    next_report = start + 15
    while pending and time.monotonic() < deadline:
        for index in tuple(pending):
            link = links[index]
            while True:
                message = link.recv_match(type='HEARTBEAT', blocking=False)
                if message is None:
                    break
                if message.type == mavutil.mavlink.MAV_TYPE_GCS:
                    continue
                system_id = message.get_srcSystem()
                port = MAVPROXY_PORT + 10 * index
                if system_id < 1 or system_id > count:
                    raise RuntimeError(
                        f'MAVProxy UDP port {port} reported unexpected system '
                        f'{system_id}; expected IDs 1 through {count}.')
                if system_id in by_system_id:
                    raise RuntimeError(
                        f'Multiple MAVProxy outputs reported system {system_id}; '
                        'refusing to control an ambiguously routed fleet.')
                by_system_id[system_id] = VehicleConnection(link, system_id)
                pending.remove(index)
                print(f'Drone {system_id} connected on UDP port {port}.')
                break
        if pending:
            now = time.monotonic()
            if now >= next_report:
                waiting = ', '.join(str(i + 1) for i in sorted(pending))
                print(f'  {count - len(pending)}/{count} connected after '
                      f'{now - start:.0f} s; still waiting on drone(s): {waiting}', flush=True)
                next_report = now + 15
            time.sleep(0.1)
    if pending:
        missing = ', '.join(str(i + 1) for i in sorted(pending))
        raise TimeoutError(
            f'No heartbeat after {timeout} s from drone index(es): {missing}. '
            'Check MAVProxy and those SITL instances.')
    # Vehicle indices in the spawn file map to ArduPilot system IDs 1..N.
    return [by_system_id[system_id] for system_id in range(1, count + 1)]
