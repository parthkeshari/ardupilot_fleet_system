# Simulator comparison and benchmark plan

Status: **draft for review.** Nothing in this page is implemented yet. The comparison
tables are a skeleton, and the benchmark harness is a plan.

Cells marked `?` are not verified. The values copied from the original comparison
(AirSim, Flightmare, Gazebo, Webots) come from that source. Everything else must be
checked against each simulator's documentation, or measured, before it is published.

## Goal

Extend the simulator comparison so it covers what matters for a drone swarm, not just a
single drone: how many drones each simulator can run in real time, how it talks to the
autopilot, and what swarm-specific effects it can model. Back the swarm columns with
numbers measured by this project instead of copied from papers.

## Table A: sensors and ecosystem

The original columns, with the four existing rows and the candidate new rows.

| Simulator | Realistic rendering | GPS | Barometer | Sonar | Radar | PX4 | ArduPilot | HITL | RGBD + LiDAR | ROS | VR |
|---|---|---|---|---|---|---|---|---|---|---|---|
| AirSim | Yes (Unreal + Unity) | Yes | Yes | No | No | Yes | Yes | Yes | Yes | Yes | Yes |
| Flightmare | Yes (Unity) | No | No | No | No | No | No | No | RGBD only | Yes | Yes |
| Gazebo | No | Yes | Yes | Yes | Yes | Yes | Yes | Yes | Yes | Yes | Yes |
| Webots | No | Yes | No | Yes | Yes | No | Yes | No | Yes | Yes | Yes |
| ArduPilot SITL (built-in physics) | No | ? | ? | ? | No | No | Yes | No | No | ? | No |
| skysim | No | ? | ? | ? | ? | ? | Yes | ? | ? | ? | No |
| MuJoCo bridge (this repo) | Basic window | Yes (from SITL) | Yes (from SITL) | No | No | No | Yes | No | No | No | No |
| Isaac Sim (with Pegasus) | Yes | ? | ? | ? | ? | Yes | ? | ? | Yes | Yes | ? |
| Aerial Gym | ? | ? | ? | ? | No | No | No | No | ? | ? | No |
| gym-pybullet-drones | Basic | No | No | No | No | No | No | No | No | No | No |
| Colosseum / Cosys-AirSim | Yes | ? | ? | ? | ? | Yes | Yes | ? | Yes | Yes | ? |

## Table B: swarm features

New columns. Fill one row per simulator, using the same row list as Table A.

| Simulator | Headless | Lock-step with autopilot | Faster than real time | Inter-drone radio / comms model | Drone-to-drone collisions | Wind / weather | Fault injection (GPS, motor, battery) | Python / gym API | GPU required | Open source / maintained |
|---|---|---|---|---|---|---|---|---|---|---|
| (same rows as Table A) | | | | | | | | | | |

Definitions:
- **Lock-step with autopilot:** the simulator waits for each autopilot frame, so a run is
  repeatable and does not depend on machine speed.
- **Inter-drone radio / comms model:** range, packet loss or jamming between drones.
- **Fault injection:** the ability to degrade GPS, kill a motor or drain a battery
  during a run.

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

Every published table must state the hardware and versions it was measured with.

## Benchmark harness plan

### Purpose

One command runs the same mission on every backend at several fleet sizes and produces
Table C automatically.

### What it does

1. **Run matrix:** backend x drone count (for example 5, 10, 20, 30, 40, 60) x 3 repeats.
2. **Fixed mission:** the same takeoff, one waypoint and landing every time, with a fixed
   spawn heading instead of the random one.
3. **System capture:** CPU model and cores, RAM, GPU, OS, and the versions of ArduPilot,
   Gazebo, MuJoCo, skysim and this repo. Stored with every result.
4. **Measurements per run:**
   - completed or not, and the reason if not (no link, never armed, timeout, crash)
   - time to GPS and EKF ready, mission duration, real-time factor
   - CPU and RAM of the whole fleet plus the physics backend, and GPU use when available
   - desired vs actual position and attitude error (already recorded by the trajectory
     recorder)
   - minimum separation between drones
   - link drops
5. **Output:** one folder per benchmark session with a CSV of every run, an automatically
   written markdown table, and plots (real-time factor vs drone count, CPU vs drone
   count, completion grid).
6. **Safety:** a timeout per run; cleanup that stops only the processes the harness
   started; a cooldown between runs; larger sizes are skipped once a backend fails twice
   in a row; an interrupted session can resume without repeating finished runs.

### Fairness rules

- Same mission, same spawn layout, same SITL parameters on every backend.
- Idle machine, one warm-up run, three repeats, report median and range.
- Real-time factor taken from the autopilots' own clock, so it means the same thing on
  every backend.

### Changes needed in the existing code

- Non-interactive flags on `run_fleet_mission.py`, for example `--layout auto
  --heading 0 --route forward:5`. Optional; without them the script behaves as today.
- Real-time factor logging from the autopilot clock. `scripts/bench_gazebo.sh` reads
  Gazebo's own topic, which only works for Gazebo.
- A `psutil` dependency for CPU and RAM.

### Out of scope at first

Isaac Sim, Aerial Gym and the other simulators need their own installs, and probably their
own machines. At first they get table rows only, with values from their documentation,
marked as not measured by this project.

## Swarm features worth adding to the system

These are separate from the benchmark and would each be their own piece of work.

- Per-drone waypoints on the map, and formation presets (line, grid, circle,
  leader-follower).
- Collision avoidance between drones, with a scenario where paths cross.
- Scenario files (YAML) holding spawn layout, route, wind and faults, so runs are
  repeatable.
- Fault tests: drop one drone mid-flight, cut communication, degrade GPS, then measure
  whether the rest recover.
- Swarm metrics: minimum separation, formation error, time to reach each waypoint,
  landing spread.
- Record and replay of a flight from the saved CSVs.
- A results page that gathers each run's plots and metrics.

## Decisions needed before implementation

1. Which machine produces the published numbers (the workstation is the likely choice).
2. Drone counts and number of repeats.
3. Which backends go first (suggested: SITL only, Gazebo including `--light`, skysim,
   MuJoCo).
4. Whether to add the non-interactive flags to `run_fleet_mission.py`.
5. Where results are stored (a `results/` folder in the repo, or the git-ignored `build/`).
6. Whether to include a second, swarm-style mission with crossing paths to measure
   minimum separation.
7. Whether Table B and the non-measured simulators are filled from documentation (marked
   unverified) or left blank until verified.
