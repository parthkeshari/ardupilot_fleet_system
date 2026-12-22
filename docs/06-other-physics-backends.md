# Other physics backends: skysim and MuJoCo

Gazebo was the wall, so I tried swapping only the physics. ArduPilot talks to any
simulator through its JSON interface (UDP, port 9002 + 10 per drone), so everything
else in this repo stays the same. Two backends work.

## skysim

[skysim](https://github.com/ID-Robots/skysim) is a headless C++ physics server. I built
it (it needs CMake 3.24 or newer) and added `--skysim`. It has no window, so I wrote a
small browser page (top-down map, altitude bars) and an optional display-only Gazebo
window (`--ghost`) that just mirrors the positions. Stock skysim puts drones on a
straight line, so I patched it to read a grid (`patches/skysim-spawn-offsets.patch`).

Result: 20 and 40 drones completed the mission, landed and disarmed. Same 20 drones in
Gazebo headless did not reach the waypoint.

## MuJoCo

I looked for an existing ArduPilot to MuJoCo bridge. The only ones I found were small
single-drone projects, so I wrote one (`src/ardupilot_fleet/mujoco_bridge.py`). One
process serves the whole fleet, each drone has its own MuJoCo state, and a drone is
stepped when its own autopilot frame arrives, so lock-step still holds.

The drone model is simple: 1.5 kg, X quad, a thrust curve like ArduPilot expects, a bit
of motor lag and drag. I did not tune it or compare it with Gazebo, so treat the
results as a scaling test, not a fidelity claim.

```bash
python scripts/run_fleet_mission.py --count 20 --mujoco --skip-ins-check --wipe
# add --headless to skip the MuJoCo window
```

| Drones | Result (one run each) |
|:--:|--|
| 1 | completed |
| 20 | completed, 0 crashes, real-time speed |
| 40 | completed, 0 crashes |
| 60 | did not finish in 10 minutes, below real time |

I did not find out what limits it at 60 (the bridge or the 60 autopilot processes).
The window is display only and costs the flight nothing I could measure.

## Side by side

| | Gazebo | skysim | MuJoCo bridge |
|--|--|--|--|
| Window | yes | browser map, optional ghost Gazebo | yes |
| 20 drones | works sometimes | works | works |
| 40 drones | no | works | works |
| Physics detail | high (Iris model) | medium | simple, untuned |


## PyBullet

`src/ardupilot_fleet/pybullet_bridge.py` serves the same ArduPilot JSON protocol as the
MuJoCo bridge, with one DIRECT PyBullet client per drone (lock-step, no drone-drone
collisions). The vehicle (mass, inertia, motor lag, drag, thrust curve) lives in
`quad_model.py` and is shared with the MuJoCo bridge, so a difference between two runs
comes from the physics engine rather than the model.

```bash
pip install pybullet
python scripts/run_fleet_mission.py --count 20 --pybullet --skip-ins-check --wipe   # --headless: no window
```

## Run summary and comparing simulators

Each run writes `build/trajectories/<timestamp>/run_summary.json` (skip it with
`--no-summary`): the simulator and version, physics step, vehicle constants, flags,
ArduPilot params, sim/wall time, then per-drone and fleet metrics (altitude overshoot,
climb time, path length, home error, roll/pitch/yaw tracking RMSE) and every drone
resampled at 4 Hz for overlay plots. Compare runs with
`python -m ardupilot_fleet.compare <run_dir> <run_dir> ... [--plot overlay.png]`.

Single-drone, 5 m forward mission, same seed-free setup, MuJoCo vs PyBullet: max altitude
4.32 vs 4.33 m, roll tracking RMSE 0.58 vs 0.63 deg, path length 10.5 vs 10.6 m.
