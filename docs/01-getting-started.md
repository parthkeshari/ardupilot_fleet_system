# Getting started

## What you need first

This repo is just the orchestration layer. It assumes you already have ArduPilot
SITL and Gazebo working. Specifically:

- **Ubuntu** (tested on 22.04-ish) and **Python 3.10**.
- An **ArduPilot source checkout that's been built for SITL**, at `~/ardupilot_sitl`
  (or point `ARDUPILOT_HOME` somewhere else). The script calls
  `Tools/autotest/sim_vehicle.py` from there.
- A **Python venv** at `~/ardupilot_sitl/venv` with `pymavlink` and `MAVProxy`
  installed. The scripts run through that venv's Python.
- **Gazebo Harmonic** installed (`gz sim` on your PATH).
- The **`ardupilot_gazebo` plugin built**, at
  `~/ardupilot_sitl/gz_ws/src/ardupilot_gazebo/` (the build must contain
  `build/libArduPilotPlugin.so`). Only needed if you use `--gazebo`.

If `sim_vehicle.py` runs on its own and you can open the stock `iris_runway`
world in Gazebo, you're ready.

## First run

Start small and skip Gazebo - this just checks the plumbing:

```bash
python scripts/run_fleet_mission.py --count 3
```

Then try it with the 3D world:

```bash
python scripts/run_fleet_mission.py --count 5 --gazebo --step-size 0.004 --skip-ins-check --wipe
```

You'll get a few prompts (spawn layout, number of waypoints, direction, distance).
`auto` layout drops the drones on a 2 m grid with a random heading.

## The flags

| Flag | What it does |
|------|--------------|
| `--count N` | Fleet size. Prompts if you leave it off. |
| `--gazebo` | Show the fleet in Gazebo Harmonic (otherwise ArduPilot's built-in physics). |
| `--headless` | Run Gazebo (or the MuJoCo bridge) with no GUI window. Much lighter; good for big fleets or servers. |
| `--light` | Gazebo only: four small foot spheres instead of the detailed collision meshes. About doubles the real-time factor at 20 drones. |
| `--skysim` | Use the skysim physics server instead of Gazebo. See [docs/06](06-other-physics-backends.md). |
| `--ghost` | With `--skysim`: open a display-only Gazebo window that mirrors the fleet. |
| `--mujoco` | Use the built-in MuJoCo bridge. Opens a MuJoCo window unless `--headless`. Needs `pip install mujoco`. |
| `--step-size S` | Gazebo physics step in seconds (default 0.001). `0.004` is the usual choice for bigger fleets - see [docs/03](03-scaling-and-performance.md). |
| `--skip-ins-check` | Skip ArduPilot's accel-consistency arming check. Useful because a lagging sim keeps resetting that check. Simulation only. |
| `--wipe` | Wipe the SITL virtual EEPROM on launch (clean parameters). |
| `--no-lockstep` | Don't make Gazebo wait for each autopilot every physics step. Faster but timing is less deterministic (didn't help the scaling problem - see docs/04). |
| `--speedup N` | SITL speedup passed through to `sim_vehicle.py`. |
| `--loop-rate {50,100,200,250,300,400}` | Force `SCHED_LOOP_RATE`. Normally picked automatically from `--step-size`. |

## A couple of things that will bite you

- **Close Gazebo between runs.** Each mission leaves Gazebo open on purpose so you
  can review the flight. If you start another run without closing it, a second
  Gazebo tries to grab the same physics ports and the flight goes haywire. Kill it
  with:
  ```bash
  for p in $(pgrep -f 'gz sim -v4'); do kill -9 $p; done
  ```
- **Stale ports.** If a previous run didn't clean up, the next launch refuses to
  start ("SITL TCP ports already have listeners"). Kill leftover `arducopter` and
  `mavproxy` processes first.
- **MAVProxy daemons leak.** The `--daemon` MAVProxy processes escape the normal
  cleanup and pile up across runs. They're light (~2% CPU total) but worth clearing
  occasionally.

<!-- TODO: screenshot of a clean first run in Gazebo -->
