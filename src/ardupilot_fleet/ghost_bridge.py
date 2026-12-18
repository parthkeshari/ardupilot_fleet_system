"""Move the ghost Gazebo models to follow skysim's vehicle positions.

Runs under the system Python (needs gz-transport's Python bindings).
Position is exact. skysim's REST API has no attitude, so the drones stay level
and the heading is estimated from the direction of travel (held when slow).
"""

import argparse
import json
import math
import time
import urllib.request

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

from ardupilot_fleet.ghost import GHOST_WORLD_NAME, REST_Z

MIN_SPEED = 0.3  # m/s below which the last heading is kept


def fetch_vehicles(port):
    with urllib.request.urlopen(f'http://127.0.0.1:{port}/vehicles', timeout=1) as r:
        return json.loads(r.read())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--count', type=int, required=True)
    parser.add_argument('--skysim-port', type=int, default=8642)
    parser.add_argument('--hz', type=float, default=20.0)
    args = parser.parse_args()
    node = Node()
    service = f'/world/{GHOST_WORLD_NAME}/set_pose_vector'
    last = {}
    yaw = {}
    period = 1.0 / args.hz
    warned = False
    while True:
        started = time.monotonic()
        try:
            vehicles = fetch_vehicles(args.skysim_port)
        except OSError:
            if not warned:
                print('ghost bridge: waiting for skysim...', flush=True)
                warned = True
            time.sleep(1)
            continue
        warned = False
        request = Pose_V()
        now = time.monotonic()
        for vehicle in vehicles:
            north, east, down = vehicle['pos_ned']
            x, y, z = east, north, -down + REST_Z
            previous = last.get(vehicle['id'])
            if previous:
                dt = max(now - previous[3], 1e-3)
                vx, vy = (x - previous[0]) / dt, (y - previous[1]) / dt
                if math.hypot(vx, vy) > MIN_SPEED:
                    yaw[vehicle['id']] = math.atan2(vy, vx)
            last[vehicle['id']] = (x, y, z, now)
            heading = yaw.get(vehicle['id'], 0.0)
            pose = request.pose.add()
            pose.name = f'ghost_{vehicle["id"]}'
            pose.position.x, pose.position.y, pose.position.z = x, y, z
            pose.orientation.z = math.sin(heading / 2)
            pose.orientation.w = math.cos(heading / 2)
        node.request(service, request, Pose_V, Boolean, 200)
        time.sleep(max(0.0, period - (time.monotonic() - started)))


if __name__ == '__main__':
    main()
