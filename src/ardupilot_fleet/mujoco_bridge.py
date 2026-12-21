"""MuJoCo physics backend for ArduPilot SITL (JSON backend, UDP 9002 + 10*i).

One process serves the whole fleet. Each drone has its own MjData over one
shared single-quad model, so drones never collide with each other and each is
stepped exactly when its own autopilot frame arrives (lock-step). ArduPilot
adds the GPS home from the swarm file, so every drone starts at the MuJoCo
origin, as with Gazebo.

World frame: x north, y west, z up. Body frame: x forward, y left, z up.
Converted to NED / FRD for ArduPilot.

Run directly:  python -m ardupilot_fleet.mujoco_bridge --count 20
"""

import argparse
import json
import select
import socket
import struct
import sys
import time

import mujoco
import numpy as np

G = 9.80665
MASS = 1.5
ARM = 0.18                 # motor offset along x and y, metres
T_MAX = 18.2               # newton per motor at full command
THRUST_EXPO = 0.65         # ArduPilot MOT_THST_EXPO default
YAW_K = 0.016              # reaction torque per newton of thrust
MOTOR_TAU = 0.03           # first-order motor lag, seconds
LIN_DRAG = 0.25            # N per (m/s)
ANG_DRAG = 0.01            # N m per (rad/s)

MAGIC16, MAGIC32 = 18458, 29569

MODEL_XML = f"""
<mujoco model="quad">
  <option timestep="0.0025" gravity="0 0 -{G}" integrator="implicitfast"/>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 1" friction="0.8 0.01 0.001"/>
    <body name="quad" pos="0 0 0.08">
      <freejoint name="root"/>
      <inertial pos="0 0 0" mass="{MASS}" diaginertia="0.035 0.046 0.075"/>
      <geom type="sphere" size="0.02" pos=" 0.15  0.15 -0.07" contype="1" conaffinity="1"/>
      <geom type="sphere" size="0.02" pos=" 0.15 -0.15 -0.07" contype="1" conaffinity="1"/>
      <geom type="sphere" size="0.02" pos="-0.15  0.15 -0.07" contype="1" conaffinity="1"/>
      <geom type="sphere" size="0.02" pos="-0.15 -0.15 -0.07" contype="1" conaffinity="1"/>
      <geom type="box" size="0.12 0.12 0.03" contype="0" conaffinity="0" rgba="0.2 0.2 0.25 1"/>
      <geom type="capsule" fromto="-0.2 -0.2 0 0.2 0.2 0" size="0.012" contype="0" conaffinity="0" rgba="0.8 0.2 0.2 1"/>
      <geom type="capsule" fromto="-0.2 0.2 0 0.2 -0.2 0" size="0.012" contype="0" conaffinity="0" rgba="0.8 0.2 0.2 1"/>
    </body>
  </worldbody>
</mujoco>
"""

# ArduCopter QUAD X order: 1 front-right CCW, 2 rear-left CCW,
# 3 front-left CW, 4 rear-right CW. Positions are body FLU (x fwd, y left).
MOTOR_POS = np.array([[ARM, -ARM], [-ARM, ARM], [ARM, ARM], [-ARM, -ARM]])
MOTOR_SPIN = np.array([-1.0, -1.0, 1.0, 1.0])   # body yaw torque sign (z up)

# NED/FRD <-> NWU/FLU is the same flip on y and z for vectors.
FLIP = np.array([1.0, -1.0, -1.0])


def thrust_from_pwm(pwm):
    u = np.clip((np.asarray(pwm, dtype=float) - 1000.0) / 1000.0, 0.0, 1.0)
    return T_MAX * ((1.0 - THRUST_EXPO) * u + THRUST_EXPO * u * u)


class Drone:
    def __init__(self, model, index, port):
        self.index = index
        self.data = mujoco.MjData(model)
        mujoco.mj_forward(model, self.data)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('0.0.0.0', port))
        self.sock.setblocking(False)
        self.motors = np.zeros(4)
        self.time = 0.0
        self.last_frame = None
        self.last_reply = None
        self.addr = None
        self.prev_vel = np.zeros(3)
        self.accel_world = np.zeros(3)
        self.connected = False

    def handle(self, model, packet):
        if len(packet) >= 8:
            magic, rate, frame = struct.unpack_from('<HHI', packet, 0)
        else:
            return None
        if magic == MAGIC16 and len(packet) >= 40:
            pwm = struct.unpack_from('<16H', packet, 8)[:4]
        elif magic == MAGIC32 and len(packet) >= 72:
            pwm = struct.unpack_from('<32H', packet, 8)[:4]
        else:
            return None
        if frame == self.last_frame and self.last_reply:
            return self.last_reply
        if self.last_frame is not None and frame < self.last_frame:
            self.reset(model)
        self.last_frame = frame
        self.connected = True
        dt = 1.0 / rate if rate > 0 else 0.0025
        self.step(model, dt, pwm)
        self.last_reply = self.state_json()
        return self.last_reply

    def reset(self, model):
        mujoco.mj_resetData(model, self.data)
        mujoco.mj_forward(model, self.data)
        self.motors[:] = 0
        self.time = 0.0
        self.accel_world[:] = 0

    def step(self, model, dt, pwm):
        d = self.data
        model.opt.timestep = dt
        target = thrust_from_pwm(pwm)
        self.motors += (target - self.motors) * (1.0 - np.exp(-dt / MOTOR_TAU))
        rot = d.xmat[1].reshape(3, 3)            # body -> world
        force_b = np.array([0.0, 0.0, self.motors.sum()])
        torque_b = np.array([
            float(np.sum(MOTOR_POS[:, 1] * self.motors)),      # roll  = y * f
            float(-np.sum(MOTOR_POS[:, 0] * self.motors)),     # pitch = -x * f
            float(np.sum(MOTOR_SPIN * YAW_K * self.motors)),
        ])
        vel = d.qvel[0:3]
        w_body = d.qvel[3:6]
        force_w = rot @ force_b - LIN_DRAG * vel
        torque_b = torque_b - ANG_DRAG * w_body
        d.xfrc_applied[1, 0:3] = force_w
        d.xfrc_applied[1, 3:6] = rot @ torque_b
        self.prev_vel = vel.copy()
        mujoco.mj_step(model, d)
        mujoco.mj_kinematics(model, d)
        self.time += dt
        self.accel_world = (d.qvel[0:3] - self.prev_vel) / dt

    def state_json(self):
        d = self.data
        rot = d.xmat[1].reshape(3, 3)
        gyro = d.qvel[3:6] * FLIP
        spec = rot.T @ (self.accel_world + np.array([0.0, 0.0, G]))
        accel = spec * FLIP
        pos = (d.xpos[1] - np.array([0.0, 0.0, 0.08])) * FLIP
        vel = d.qvel[0:3] * FLIP
        c = np.diag(FLIP)
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, (c @ rot @ c).flatten())
        return (json.dumps({
            'timestamp': self.time,
            'imu': {'gyro': gyro.tolist(), 'accel_body': accel.tolist()},
            'position': pos.tolist(),
            'velocity': vel.tolist(),
            'quaternion': quat.tolist(),
        }, separators=(',', ':')) + '\n').encode()


def display_xml(count):
    """Visual-only scene with one quad per drone (no physics, no contacts)."""
    bodies = []
    for i in range(count):
        r, g, b = (0.25 + 0.7 * ((i * 37) % 10) / 10, 0.25 + 0.7 * ((i * 17) % 10) / 10,
                   0.25 + 0.7 * ((i * 53) % 10) / 10)
        bodies.append(f"""
    <body name="d{i}" pos="0 0 0.08"><freejoint/>
      <geom type="box" size="0.12 0.12 0.03" rgba="{r:.2f} {g:.2f} {b:.2f} 1" contype="0" conaffinity="0"/>
      <geom type="capsule" fromto="-0.2 -0.2 0 0.2 0.2 0" size="0.012" rgba="0.1 0.1 0.1 1" contype="0" conaffinity="0"/>
      <geom type="capsule" fromto="-0.2 0.2 0 0.2 -0.2 0" size="0.012" rgba="0.1 0.1 0.1 1" contype="0" conaffinity="0"/>
      <geom type="box" size="0.05 0.015 0.015" pos="0.14 0 0" rgba="1 0.3 0.1 1" contype="0" conaffinity="0"/>
    </body>""")
    return f"""<mujoco model="fleet_view">
  <visual><global offwidth="1280" offheight="720"/><headlight ambient="0.5 0.5 0.5"/></visual>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.25 0.28 0.3" rgb2="0.32 0.35 0.38" width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="40 40" reflectance="0.1"/>
  </asset>
  <worldbody>
    <light pos="0 0 30" dir="0 0 -1" diffuse="0.7 0.7 0.7"/>
    <geom type="plane" size="200 200 0.1" material="grid"/>{''.join(bodies)}
  </worldbody>
</mujoco>"""


def serve(count, offsets=None, gui=False, base_port=9002, spacing=10, status_every=5.0):
    model = mujoco.MjModel.from_xml_string(MODEL_XML)
    view = None
    if gui:
        from mujoco import viewer as mjviewer
        vmodel = mujoco.MjModel.from_xml_string(display_xml(count))
        vdata = mujoco.MjData(vmodel)
        # offsets are (north, east); world is x north, y west.
        origin = np.array([[n, -e] for n, e in (offsets or [(0, 0)] * count)])
        view = mjviewer.launch_passive(vmodel, vdata)
        view.cam.lookat[:] = [origin[:, 0].mean(), origin[:, 1].mean(), 2.0]
        view.cam.distance = max(15.0, 4.0 * np.sqrt(count) + 8.0)
        view.cam.elevation = -35
        view.cam.azimuth = 180
    next_view = 0.0
    drones = [Drone(model, i, base_port + spacing * i) for i in range(count)]
    by_fd = {d.sock.fileno(): d for d in drones}
    print(f'mujoco bridge: {count} drone(s) on UDP {base_port}+{spacing}*i', flush=True)
    last_status = time.time()
    frames = 0
    while True:
        ready, _, _ = select.select(list(by_fd), [], [], 0.02 if view else 0.5)
        if view is not None and time.time() >= next_view:
            next_view = time.time() + 1 / 30
            if not view.is_running():
                print('mujoco bridge: viewer closed, continuing headless', flush=True)
                view = None
            else:
                for i, drone in enumerate(drones):
                    vdata.qpos[7 * i:7 * i + 3] = drone.data.qpos[0:3] + [*origin[i], 0.0]
                    vdata.qpos[7 * i + 3:7 * i + 7] = drone.data.qpos[3:7]
                mujoco.mj_forward(vmodel, vdata)
                view.sync()
        for fd in ready:
            drone = by_fd[fd]
            while True:
                try:
                    packet, addr = drone.sock.recvfrom(512)
                except BlockingIOError:
                    break
                reply = drone.handle(model, packet)
                if reply:
                    drone.sock.sendto(reply, addr)
                    frames += 1
        now = time.time()
        if now - last_status >= status_every:
            up = sum(d.connected for d in drones)
            print(f'mujoco bridge: {up}/{count} connected, '
                  f'{frames / (now - last_status):.0f} frames/s', flush=True)
            frames, last_status = 0, now


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--count', type=int, required=True)
    parser.add_argument('--gui', action='store_true', help='open a MuJoCo window')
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
