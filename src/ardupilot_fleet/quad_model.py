"""Vehicle parameters and JSON-protocol helpers shared by the physics bridges.

Both the MuJoCo and PyBullet bridges import this, so they fly exactly the same
quad and any difference in a run comparison comes from the physics engine.

World frame: x north, y west, z up. Body frame: x forward, y left, z up.
Converted to NED / FRD for ArduPilot.
"""

import json
import struct

import numpy as np

G = 9.80665
MASS = 1.5
INERTIA = (0.035, 0.046, 0.075)   # diagonal, kg m^2
ARM = 0.18                 # motor offset along x and y, metres
T_MAX = 18.2               # newton per motor at full command
THRUST_EXPO = 0.65         # ArduPilot MOT_THST_EXPO default
YAW_K = 0.016              # reaction torque per newton of thrust
MOTOR_TAU = 0.03           # first-order motor lag, seconds
LIN_DRAG = 0.25            # N per (m/s)
ANG_DRAG = 0.01            # N m per (rad/s)
REST_HEIGHT = 0.08         # body origin height when sitting on the ground, metres
FOOT = 0.15                # landing-foot offset along x and y, metres
FOOT_DROP = -0.07          # landing-foot z in the body frame
FOOT_RADIUS = 0.02

MAGIC16, MAGIC32 = 18458, 29569

# ArduCopter QUAD X order: 1 front-right CCW, 2 rear-left CCW,
# 3 front-left CW, 4 rear-right CW. Positions are body FLU (x fwd, y left).
MOTOR_POS = np.array([[ARM, -ARM], [-ARM, ARM], [ARM, ARM], [-ARM, -ARM]])
MOTOR_SPIN = np.array([-1.0, -1.0, 1.0, 1.0])   # body yaw torque sign (z up)

# NED/FRD <-> NWU/FLU is the same flip on y and z for vectors.
FLIP = np.array([1.0, -1.0, -1.0])


def thrust_from_pwm(pwm):
    u = np.clip((np.asarray(pwm, dtype=float) - 1000.0) / 1000.0, 0.0, 1.0)
    return T_MAX * ((1.0 - THRUST_EXPO) * u + THRUST_EXPO * u * u)


def parse_packet(packet):
    """ArduPilot servo packet -> (rate, frame, first four PWMs) or None."""
    if len(packet) < 8:
        return None
    magic, rate, frame = struct.unpack_from('<HHI', packet, 0)
    if magic == MAGIC16 and len(packet) >= 40:
        return rate, frame, struct.unpack_from('<16H', packet, 8)[:4]
    if magic == MAGIC32 and len(packet) >= 72:
        return rate, frame, struct.unpack_from('<32H', packet, 8)[:4]
    return None


def motor_wrench(motors):
    """Per-motor thrusts -> (total thrust, body torque) in the body frame."""
    torque = np.array([
        float(np.sum(MOTOR_POS[:, 1] * motors)),      # roll  = y * f
        float(-np.sum(MOTOR_POS[:, 0] * motors)),     # pitch = -x * f
        float(np.sum(MOTOR_SPIN * YAW_K * motors)),
    ])
    return float(motors.sum()), torque


def rot_to_quat(rot):
    """3x3 rotation matrix -> quaternion [w, x, y, z]."""
    m = np.asarray(rot, dtype=float)
    t = np.trace(m)
    if t > 0:
        s = 2.0 * np.sqrt(t + 1.0)
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k])
        q = [0.0] * 4
        q[0] = (m[k, j] - m[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (m[j, i] + m[i, j]) / s
        q[1 + k] = (m[k, i] + m[i, k]) / s
    q = np.array(q)
    return q / np.linalg.norm(q)


def encode_state(time_s, rot, accel_world, w_body, pos_world, vel_world):
    """Build the JSON reply from world-frame (NWU) state."""
    c = np.diag(FLIP)
    spec = rot.T @ (accel_world + np.array([0.0, 0.0, G]))
    return (json.dumps({
        'timestamp': time_s,
        'imu': {'gyro': (w_body * FLIP).tolist(), 'accel_body': (spec * FLIP).tolist()},
        'position': ((pos_world - np.array([0.0, 0.0, REST_HEIGHT])) * FLIP).tolist(),
        'velocity': (vel_world * FLIP).tolist(),
        'quaternion': rot_to_quat(c @ rot @ c).tolist(),
    }, separators=(',', ':')) + '\n').encode()
