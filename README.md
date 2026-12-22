# ArduPilot Fleet Mission (Multi-Drone SITL)

Fly a fleet of ArduCopter drones in simulation. This tool spins up N copies of
ArduPilot SITL, optionally drops them into a shared Gazebo Harmonic world,
connects to each over MAVLink, arms them, runs a simple waypoint mission, and
lands them - all from one command.

It started as a way to watch a small swarm take off together. Along the way I ran
into a wall at ~15-20 drones (some drones would wobble and drop out of the sky),
and most of this repo's docs are the write-up of chasing that down. If you only
care about running it, jump to [Quick start](#quick-start). If you hit the
falling-drones problem, read
[The thrust-loss problem](docs/04-root-cause-and-fixes.md).

<!-- TODO: add a hero GIF/screenshot of the fleet taking off here -->
<!-- ![fleet taking off](docs/media/fleet_takeoff.gif) -->

---

## What it does

- Launches any number of ArduCopter SITL instances (`sim_vehicle.py`, one MAVLink
  endpoint each).
- Optionally builds a Gazebo world with one Iris model per drone, spaced on a grid.
- Waits for GPS + EKF on every vehicle, checks the spawn homes are actually
  distinct, then arms and takes off the whole fleet together.
- Flies a short home-relative route you type in, hovers, returns, and lands.
- Cleans up SITL/MAVProxy on exit (Gazebo is left open on purpose so you can
  review the flight).

## Quick start

```bash
# plain SITL, no 3D world (fast, good for a sanity check)
python scripts/run_fleet_mission.py --count 5

# with Gazebo Harmonic (what you actually watch)
python scripts/run_fleet_mission.py --count 10 --gazebo --step-size 0.004 --skip-ins-check --wipe

# with skysim instead of Gazebo (holds 20 and 40 drones, see docs/06).
# It prints a live viewer URL (http://127.0.0.1:8700/): top-down map plus per-drone altitude and status.
# Add --ghost for a display-only 3D Gazebo window that mirrors the fleet (see report.md E.4).
# The viewer lives only while the controller runs; standalone: python -m ardupilot_fleet.viewer
python scripts/run_fleet_mission.py --count 20 --skysim --skip-ins-check --wipe

# with the built-in MuJoCo bridge (opens a MuJoCo window; add --headless to skip it)
python scripts/run_fleet_mission.py --count 20 --mujoco --skip-ins-check --wipe

# same vehicle on the built-in PyBullet bridge (pip install pybullet)
python scripts/run_fleet_mission.py --count 20 --pybullet --skip-ins-check --wipe

# every run also writes run_summary.json (simulator, settings, metrics; --no-summary to skip).
# Compare runs from different simulators:
python -m ardupilot_fleet.compare build/trajectories/<runA> build/trajectories/<runB> --plot overlay.png
```

It then asks a few questions on the terminal, e.g.:

```
Spawn layout [auto/manual]: auto
Number of waypoints (1-20): 1
Waypoint 1 direction (forward/back/right/left): forward
Distance in metres: 5
```

Full setup and every flag is in [docs/01-getting-started.md](docs/01-getting-started.md).

<!-- TODO: screenshot of the terminal prompts + a running mission -->

## Documentation

| Doc | What's in it |
|-----|--------------|
| [01 - Getting started](docs/01-getting-started.md) | Install, prerequisites, flags, first run |
| [02 - How it works](docs/02-how-it-works.md) | Architecture: SITL, MAVLink, the Gazebo bridge |
| [03 - Scaling & performance](docs/03-scaling-and-performance.md) | How it behaves at 3 → 20 drones (resources + time table) |
| [04 - The thrust-loss problem](docs/04-root-cause-and-fixes.md) | Why drones fell at 15-20, and the two fixes I shipped |
| [05 - Going bigger](docs/05-going-bigger.md) | Ways to push past ~20 and what I tried |
| [06 - Other physics backends](docs/06-other-physics-backends.md) | skysim and MuJoCo, which both held 20 and 40 |
| [07 - Simulator comparison and benchmark plan](docs/07-simulator-comparison-and-benchmark-plan.md) | Draft comparison tables and the planned benchmark harness |

## The short version of the hard part

At 3 drones everything is smooth. At 15-20 in a single Gazebo world, drones
sometimes wobble, sink at full throttle, and get shut off mid-air
(`Potential Thrust Loss` → crash disarm). After a lot of log-digging the cause
turned out **not** to be the flight code or a tuning value - it's that **one Gazebo
physics thread can't reliably keep that many drones in sync in real time**. The
autopilots stay healthy; the simulator falls behind, the timing gets ragged, and
ragged timing makes a quad wobble.

The surprising part: it's **not a hard "too many drones" cutoff - it's stochastic
and depends on how busy the machine is.** In my measured runs, 15 and 20 drones
sometimes completed *perfectly*, and the failures lined up with system load spikes
(often a leftover Gazebo server from a previous run). So the practical advice is
**close Gazebo between runs and keep the machine quiet** - that alone turns a lot of
failures into clean flights. Using cheaper drone collision shapes (`--light`) and running
headless helped too, and the Gazebo window itself made flights worse. Two code fixes are in already (they kill the false
`Potential Thrust Loss` alarms and clean up the sim's frame timing). For *reliable*
20-in-one-world, the real cure is architectural. Full story and the measured numbers:
[docs/03](docs/03-scaling-and-performance.md),
[docs/04](docs/04-root-cause-and-fixes.md), [docs/05](docs/05-going-bigger.md).

What finally worked at 20 and 40 drones was swapping Gazebo for a different physics
engine. skysim and a small MuJoCo bridge I wrote both completed 20 and 40 drone runs
(one run each, so not a proof). See [docs/06](docs/06-other-physics-backends.md).

## Repo layout

```
scripts/run_fleet_mission.py   # entry point
src/ardupilot_fleet/           # the package (config, sitl, gazebo, skysim, mujoco_bridge, fleet, mission, ...)
patches/                       # skysim spawn-grid patch + ArduPilot run_in_terminal_window fix
build/                         # generated world/params/run logs (gitignored bits)
docs/                          # the docs linked above
report.md                      # detailed engineering log of the investigation
```

## Requirements (short)

- Ubuntu 22.04, Python 3.10, an ArduPilot SITL checkout + build with a venv, and one ArduPilot patch
  (`patches/ardupilot-run-in-terminal-window.patch`). For Gazebo: Gazebo Harmonic and the
  `ardupilot_gazebo` plugin built. For `--mujoco`: `pip install mujoco` in the venv. For `--skysim`: a built skysim.
  Nothing is assumed to be installed; step-by-step setup and a troubleshooting table are in [docs/01](docs/01-getting-started.md).
