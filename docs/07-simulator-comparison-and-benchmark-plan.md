# Simulator comparison and benchmark plan

Status: **draft for review.** The benchmark harness is a plan and nothing for it is
implemented yet. Tables A and B are filled from public project pages (see the notes below
Table B for sources and the cells that still need checking). Table C needs measurements.

## Goal

Extend the simulator comparison so it covers what matters for a drone swarm, not just a
single drone: how many drones each simulator can run in real time, how it talks to the
autopilot, and what swarm-specific effects it can model. Back the swarm columns with
numbers measured by this project instead of copied from papers.

## How to read Tables A and B

- **Yes / No** means the source stated it.
- **Partial** means a related or limited feature exists. The notes below explain it.
- **Not found** means the pages checked did not say either way. It does **not** mean "No".
  Most simulators have many features that their landing pages do not list.
- **Not applicable** means the question does not apply to that simulator.
- Each cell comes from one of: `[web]` the project's own page or documentation, fetched
  on 2026-12-22; `[src]` ArduPilot or skysim source or README on the development PC;
  `[ours]` this project's own runs. Sources and caveats per simulator are listed after
  Table B.
- The AirSim, Flightmare, Gazebo and Webots rows of Table A are copied unchanged from the
  original comparison.

## Table A: sensors and ecosystem

| Simulator | Realistic rendering | GPS | Barometer | Sonar | Radar | PX4 | ArduPilot | HITL | RGBD + LiDAR | ROS | VR |
|---|---|---|---|---|---|---|---|---|---|---|---|
| AirSim | Yes (Unreal + Unity) | Yes | Yes | No | No | Yes | Yes | Yes | Yes | Yes | Yes |
| Flightmare | Yes (Unity) | No | No | No | No | No | No | No | RGBD only | Yes | Yes |
| Gazebo | No | Yes | Yes | Yes | Yes | Yes | Yes | Yes | Yes | Yes | Yes |
| Webots | No | Yes | No | Yes | Yes | No | Yes | No | Yes | Yes | Yes |
| ArduPilot SITL (built-in physics) | No | Yes (simulated by SITL) | Yes (simulated by SITL) | Yes (SIM_SONAR parameters) | No | No | Yes | No | No | Not found | No |
| skysim | Partial (rasterised camera view of a scanned city) | Yes (through ArduPilot) | Yes (through ArduPilot) | Partial (optional rangefinder raycasts) | No | Not found | Yes | No (SITL only) | Camera only, no depth or LiDAR found | No (README: no ROS) | No |
| MuJoCo bridge (this repo) | Partial (basic window) | Yes (from SITL) | Yes (from SITL) | No | No | No | Yes | No | No | No | No |
| Isaac Sim (with Pegasus) | Yes (RTX renderer) | Not found | Not found | Not found | Not found | Yes (Pegasus targets PX4 1.14.3) | Partial (experimental interface) | Not found | Not found | Yes (ROS 2) | Not found |
| Aerial Gym | Partial (custom Warp-based renderer) | Not found | Not found | Not found | Not found | Not found | Not found | Not found | Yes (GPU LiDAR and depth camera) | Not found | Not found |
| gym-pybullet-drones | Partial (PyBullet) | No | No | No | No | No (Betaflight SITL only) | No | No | RGBD views, no LiDAR | Yes (ROS 2 / Python) | No |
| Colosseum / Cosys-AirSim | Yes (Unreal Engine) | Not found | Not found | Yes (Cosys echo sensor) | Yes (Cosys echo sensor) | Yes | Yes (Colosseum) | Yes (PX4) | LiDAR yes (Cosys GPU LiDAR), depth not found | Yes (ROS and ROS 2) | Not found |

## Table B: swarm features

| Simulator | Headless | Lock-step with autopilot | Faster than real time | Inter-drone radio / comms model | Drone-to-drone collisions | Wind / weather | Fault injection (GPS, motor, battery) | Python / gym API | GPU required | Open source / maintained |
|---|---|---|---|---|---|---|---|---|---|---|
| AirSim | Partial (NoDisplay view mode) | Yes (PX4 lockstep default) | Yes (ClockSpeed setting) | Not found | Partial (collision settings exist; behaviour not documented) | Yes (wind vector, weather API) | Not found | Yes (Python client) | Not found | MIT; retired by Microsoft in 2022 |
| Flightmare | Partial (physics runs without Unity) | Not found | Not found | Not found | Not found | Not found | Not found | Yes (RL / Gym API) | Not found | MIT; README updates stop in 2020 |
| Gazebo | Yes (server mode) | Yes (with the ArduPilot plugin) | Yes (real-time factor setting) | Partial (comms plugins, unverified) | Yes (shared physics world) | Yes (WindPlugin) | Not found | Partial (bindings, unverified) | No for the server (ran on integrated graphics) | Apache-2.0; Harmonic supported to May 2029 |
| Webots | Partial (--no-rendering and --batch options) | Not found | Yes (--mode=fast) | Yes (Emitter / Receiver radio devices with range and channel) | Yes (physics engine) | Not found | Not found | Yes (Python controllers) | Not found | Apache-2.0; actively developed |
| ArduPilot SITL (built-in physics) | Yes (console process) | Not applicable (physics inside the autopilot) | Yes (--speedup) | No | No (no shared world) | Yes (SIM_WIND_SPD, SIM_WIND_DIR, SIM_WIND_TURB) | Yes (SIM_ENGINE_FAIL, SIM_ACC_FAIL, SIM_GYR_FAIL, SIM_BATT_VOLTAGE) | Via MAVLink (pymavlink, MAVProxy) | No | GPL-3.0; actively developed |
| skysim | Yes | Yes (strict lockstep mode) | Yes (README claims about 5x real time headroom at 200 quads; not verified by us) | Partial (simulated 4G/LTE radio field per vehicle, not a drone-to-drone link) | Yes (one shared physics world) | Yes (steady wind plus seeded gusts) | Not found | Partial (REST API; no Python API stated) | No (no renderer) | GPL-3.0 |
| MuJoCo bridge (this repo) | Yes (--headless) | Yes (a drone steps when its autopilot frame arrives) | Not tested | No | No (each drone has its own state) | No | Not tested | Yes (Python) | No | MIT (this repo) |
| Isaac Sim (with Pegasus) | Not found | Not found | Not found | Not found | Not found | Not found | Not found | Yes (Pegasus Python interface) | Yes (RTX GPU, 16 GB VRAM minimum) | Pegasus BSD-3, released Oct 2025; Isaac Sim free under NVIDIA licence |
| Aerial Gym | Not found | Not applicable (no autopilot loop) | Not found (training speed only) | Not found | Not found | Not found | Not found | Partial (RL training scripts; language not stated) | Yes (built on Isaac Gym, controllers on GPU) | BSD-3; second release |
| gym-pybullet-drones | Yes (gui=False) | Not applicable | Yes (documented speed-up over wall clock) | Not found | Not found | Not found | Not found | Yes (Gymnasium, PettingZoo, RLlib) | No (CPU rendering; GPU optional) | MIT; actively developed |
| Colosseum / Cosys-AirSim | Not found | Not found | Not found | Not found | Not found | Not found | Not found | Yes (Python client) | Not found | MIT; Colosseum archived, Cosys-AirSim says no active updates |

Definitions:
- **Lock-step with autopilot:** the simulator waits for each autopilot frame, so a run is
  repeatable and does not depend on machine speed.
- **Inter-drone radio / comms model:** range, packet loss or jamming between drones.
- **Fault injection:** the ability to degrade GPS, kill a motor or drain a battery
  during a run.

### Notes and sources

- **AirSim** `[web]`: github.com/microsoft/AirSim and microsoft.github.io/AirSim/settings.
  The settings page documents `ClockSpeed` (above 1 is faster than real time, with a
  warning that quality may drop), a world-frame wind vector, `NoDisplay` view mode (freezes
  main-screen rendering only) and `Lockstep` for PX4. The Colosseum README says Microsoft
  shut the project down in July 2022. The Python client is listed in the repo.
- **Flightmare** `[web]`: github.com/uzh-rpg/flightmare. README says rendering and
  physics run independently, an RL API simulates "hundreds of quadrotors in parallel", and
  a VR headset can be used. The gym-pybullet-drones comparison table also lists a Gym
  interface for it. The page shows no updates after 2020, so treat it as inactive
  (unverified).
- **Gazebo** `[web]` and `[ours]`: gazebosim.org (feature comparison page): `WindPlugin`
  supported, GPS and air pressure sensors supported, Harmonic supported to May 2029. Headless
  server mode, lock-step with the ArduPilot plugin, and the physics-only run on integrated
  graphics come from this project's own runs. The comms and Python cells are from general
  knowledge and need checking.
- **Webots** `[web]`: github.com/cyberbotics/webots and the user-guide source.
  `--no-rendering`, `--batch` and `--mode=fast` are documented command-line options. The
  Emitter node supports `radio`, `serial` and `infra-red` types with range and channel.
  Controllers can be written in Python. Apache-2.0, with nightly CI.
- **ArduPilot SITL** `[src]`: checked in the local ArduPilot source (`SIM_WIND_SPD`,
  `SIM_WIND_DIR`, `SIM_WIND_TURB`, `SIM_ENGINE_FAIL`, `SIM_ACC_FAIL`, `SIM_GYR_FAIL`,
  `SIM_BATT_VOLTAGE`, `SIM_SONAR_*`, and `sim_vehicle.py --speedup`). GPL-3.0 per
  `COPYING.txt`. Other GPS and battery fault parameters probably exist but were not
  confirmed.
- **skysim** `[src]`: its README and `docs/RADIO.md`. Headless with no renderer, strict
  lockstep mode, shared Jolt world with real drone-to-drone collisions, seeded wind and
  gusts, an optional camera stream, and a simulated LTE radio field. The "about 200 quads
  at 800 Hz with 5x real-time headroom" figure is the vendor's own claim. GPL-3.0.
- **MuJoCo bridge** `[ours]`: see [docs/06](06-other-physics-backends.md).
- **Isaac Sim and Pegasus** `[web]`: github.com/PegasusSimulator and the Isaac Sim
  requirements page. Pegasus supports PX4 (1.14.3) and an experimental ArduPilot interface,
  multirotors only, with a Python control interface and Isaac Sim 5.1.0. Isaac Sim
  requires an NVIDIA RTX GPU (RTX 4080 / 16 GB listed as the minimum); GPUs without RT cores
  are unsupported. The pages fetched did not state headless operation, so it stays
  "Not found" even though Isaac Sim is widely run in containers.
- **Aerial Gym** `[web]`: github.com/ntnu-arl/aerial_gym_simulator. Built on NVIDIA Isaac
  Gym, simulates thousands of MAVs, GPU-accelerated LiDAR and camera sensors, BSD-3. Isaac
  Lab and Isaac Sim support is described as under development.
- **gym-pybullet-drones** `[web]`: its README, including its own comparison with AirSim
  and Flightmare (HITL: No, ROS 2 / Python interface, aerodynamic effects: drag, downwash,
  ground effect). Documents `gui=False` and a measured simulation speed-up over wall clock.
  The main branch uses Gymnasium. PX4 and ArduPilot are only reachable through a separate
  project.
- **Colosseum / Cosys-AirSim** `[web]`: github.com/CodexLabsLLC/Colosseum (public archive,
  Unreal Engine 5.6) and github.com/Cosys-Lab/Cosys-AirSim (MIT, GPU LiDAR, echo sensor
  for sonar and radar, ROS and ROS 2). The Cosys README says the repo will not be actively
  updated, yet its main branch targets Unreal 5.8; both statements are quoted as found.

### Still to verify

Most "Not found" cells need a closer look at each project's own documentation, not the
landing page. In particular: headless operation and faster-than-real-time for Isaac Sim,
Aerial Gym and the AirSim forks; wind and fault injection for Gazebo, Webots and Isaac Sim;
and the Gazebo comms and Python cells. Anything that gets verified should have its source
added to the notes.

## Table C: measured scaling (this project only)

This table is the most valuable one, because it comes from our own runs. Values below are
from earlier single runs on the first development PC (16 threads, 15 GB RAM) and must be
re-measured on the target machine.

| Backend | 10 drones | 20 | 30 | 40 | 60 | Real-time factor | CPU / RAM per drone |
|---|---|---|---|---|---|---|---|
| Gazebo, stock meshes | Completed | Unreliable | Failed | - | - | to measure | to measure |
| Gazebo `--light` | to measure | 4 of 5 completed | Completed | Completed | - | to measure | to measure |
| skysim | to measure | Completed | - | Completed | to measure | to measure | to measure |
| MuJoCo bridge | to measure | Completed | - | Completed | Not real time | to measure | to measure |
| ArduPilot SITL only | to measure | to measure | to measure | to measure | to measure | to measure | to measure |

