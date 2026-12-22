"""PyBullet physics backend for ArduPilot SITL (JSON backend, UDP 9002 + 10*i).

Same job and same vehicle (see quad_model.py) as mujoco_bridge.py, with
PyBullet doing the rigid-body integration. One process serves the whole fleet;
each drone lives in its own DIRECT physics client so drones never collide and
each is stepped exactly when its own autopilot frame arrives (lock-step).

Run directly:  python -m ardupilot_fleet.pybullet_bridge --count 20
"""

import argparse
import select
import socket
import sys
import time

import numpy as np
import pybullet as pb

from .quad_model import (
    ANG_DRAG, FOOT, FOOT_DROP, FOOT_RADIUS, G, INERTIA, LIN_DRAG, MASS, MOTOR_TAU,
    REST_HEIGHT, encode_state, motor_wrench, parse_packet, thrust_from_pwm)

FEET = [(sx * FOOT, sy * FOOT, FOOT_DROP) for sx in (1, -1) for sy in (1, -1)]


def _rot(quat_xyzw):
    return np.array(pb.getMatrixFromQuaternion(quat_xyzw)).reshape(3, 3)


class Drone:
    def __init__(self, index, port):
        self.index = index
        self.client = pb.connect(pb.DIRECT)
        self.floor = pb.createMultiBody(
            0, pb.createCollisionShape(pb.GEOM_BOX, halfExtents=[500, 500, 0.5], physicsClientId=self.client),
            basePosition=[0, 0, -0.5], physicsClientId=self.client)
        pb.changeDynamics(self.floor, -1, lateralFriction=0.8, physicsClientId=self.client)
        shape = pb.createCollisionShapeArray(
            [pb.GEOM_SPHERE] * 4, radii=[FOOT_RADIUS] * 4, collisionFramePositions=FEET,
            physicsClientId=self.client)
        self.body = pb.createMultiBody(
            MASS, shape, basePosition=[0, 0, REST_HEIGHT], physicsClientId=self.client)
        # PyBullet adds 4% damping by default; drag is applied explicitly instead.
        pb.changeDynamics(self.body, -1, localInertiaDiagonal=INERTIA, linearDamping=0.0,
                          angularDamping=0.0, lateralFriction=0.8, physicsClientId=self.client)
        pb.setGravity(0, 0, -G, physicsClientId=self.client)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('0.0.0.0', port))
        self.sock.setblocking(False)
        self.motors = np.zeros(4)
        self.time = 0.0
        self.dt = None
        self.last_frame = None
        self.last_reply = None
        self.accel_world = np.zeros(3)
        self.connected = False

    def pose(self):
        pos, quat = pb.getBasePositionAndOrientation(self.body, physicsClientId=self.client)
        return np.array(pos), quat

    def handle(self, packet):
        parsed = parse_packet(packet)
        if parsed is None:
            return None
        rate, frame, pwm = parsed
        if frame == self.last_frame and self.last_reply:
            return self.last_reply
        if self.last_frame is not None and frame < self.last_frame:
            self.reset()
        self.last_frame = frame
        self.connected = True
        self.step(1.0 / rate if rate > 0 else 0.0025, pwm)
        self.last_reply = self.state()
        return self.last_reply

    def reset(self):
        pb.resetBasePositionAndOrientation(self.body, [0, 0, REST_HEIGHT], [0, 0, 0, 1],
                                           physicsClientId=self.client)
        pb.resetBaseVelocity(self.body, [0, 0, 0], [0, 0, 0], physicsClientId=self.client)
        self.motors[:] = 0
        self.time = 0.0
        self.accel_world[:] = 0

    def step(self, dt, pwm):
        c = self.client
        if dt != self.dt:
            pb.setPhysicsEngineParameter(fixedTimeStep=dt, numSubSteps=1, physicsClientId=c)
            self.dt = dt
        target = thrust_from_pwm(pwm)
        self.motors += (target - self.motors) * (1.0 - np.exp(-dt / MOTOR_TAU))
        pos, quat = self.pose()
        rot = _rot(quat)
        vel, w_world = (np.array(v) for v in pb.getBaseVelocity(self.body, physicsClientId=c))
        thrust, torque_b = motor_wrench(self.motors)
        torque_b = torque_b - ANG_DRAG * (rot.T @ w_world)
        force_w = rot @ np.array([0.0, 0.0, thrust]) - LIN_DRAG * vel
        pb.applyExternalForce(self.body, -1, force_w.tolist(), pos.tolist(), pb.WORLD_FRAME, physicsClientId=c)
        pb.applyExternalTorque(self.body, -1, (rot @ torque_b).tolist(), pb.WORLD_FRAME, physicsClientId=c)
        pb.stepSimulation(physicsClientId=c)
        self.time += dt
        new_vel = np.array(pb.getBaseVelocity(self.body, physicsClientId=c)[0])
        self.accel_world = (new_vel - vel) / dt

    def state(self):
        pos, quat = self.pose()
        rot = _rot(quat)
        vel, w_world = (np.array(v) for v in pb.getBaseVelocity(self.body, physicsClientId=self.client))
        return encode_state(self.time, rot, self.accel_world, rot.T @ w_world, pos, vel)


class View:
    """Optional display-only window: one box per drone in a single GUI client."""

    def __init__(self, count, offsets):
        self.client = pb.connect(pb.GUI)
        pb.configureDebugVisualizer(pb.COV_ENABLE_GUI, 0, physicsClientId=self.client)
        pb.createMultiBody(0, pb.createCollisionShape(pb.GEOM_BOX, halfExtents=[500, 500, 0.05],
                           physicsClientId=self.client), basePosition=[0, 0, -0.05],
                           physicsClientId=self.client)
        # offsets are (north, east); world is x north, y west.
        self.origin = [(n, -e) for n, e in (offsets or [(0, 0)] * count)]
        self.bodies = []
        for i in range(count):
            hue = [0.25 + 0.7 * ((i * m) % 10) / 10 for m in (37, 17, 53)]
            visual = pb.createVisualShape(pb.GEOM_BOX, halfExtents=[0.2, 0.2, 0.03],
                                          rgbaColor=hue + [1], physicsClientId=self.client)
            self.bodies.append(pb.createMultiBody(0, -1, visual, basePosition=[0, 0, REST_HEIGHT],
                                                  physicsClientId=self.client))
        mx = float(np.mean([o[0] for o in self.origin]))
        my = float(np.mean([o[1] for o in self.origin]))
        pb.resetDebugVisualizerCamera(max(15.0, 4.0 * np.sqrt(count) + 8.0), 90, -35, [mx, my, 2.0],
                                      physicsClientId=self.client)

    def sync(self, drones):
        for body, (ox, oy), drone in zip(self.bodies, self.origin, drones):
            pos, quat = drone.pose()
            pb.resetBasePositionAndOrientation(body, (pos + [ox, oy, 0.0]).tolist(), quat,
                                               physicsClientId=self.client)

    def running(self):
        return pb.isConnected(self.client)


def serve(count, offsets=None, gui=False, base_port=9002, spacing=10, status_every=5.0):
    view = View(count, offsets) if gui else None
    drones = [Drone(i, base_port + spacing * i) for i in range(count)]
    by_fd = {d.sock.fileno(): d for d in drones}
    print(f'pybullet bridge: {count} drone(s) on UDP {base_port}+{spacing}*i', flush=True)
    last_status, frames, next_view = time.time(), 0, 0.0
    while True:
        ready, _, _ = select.select(list(by_fd), [], [], 0.02 if view else 0.5)
        if view is not None and time.time() >= next_view:
            next_view = time.time() + 1 / 30
            try:
                if not view.running():
                    raise pb.error('closed')
                view.sync(drones)
            except pb.error:
                print('pybullet bridge: viewer closed, continuing headless', flush=True)
                view = None
        for fd in ready:
            drone = by_fd[fd]
            while True:
                try:
                    packet, addr = drone.sock.recvfrom(512)
                except BlockingIOError:
                    break
                reply = drone.handle(packet)
                if reply:
                    drone.sock.sendto(reply, addr)
                    frames += 1
        now = time.time()
        if now - last_status >= status_every:
            up = sum(d.connected for d in drones)
            print(f'pybullet bridge: {up}/{count} connected, '
                  f'{frames / (now - last_status):.0f} frames/s', flush=True)
            frames, last_status = 0, now


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--count', type=int, required=True)
    parser.add_argument('--gui', action='store_true', help='open a PyBullet window')
    parser.add_argument('--offsets', help='file with one north,east line per drone')
    args = parser.parse_args()
    offsets = None
    if args.offsets:
        offsets = [tuple(float(v) for v in line.split(',')) for line in open(args.offsets) if line.strip()]
    try:
        serve(args.count, offsets, args.gui)
    except KeyboardInterrupt:
        sys.exit(0)


if __name__ == '__main__':
    main()
