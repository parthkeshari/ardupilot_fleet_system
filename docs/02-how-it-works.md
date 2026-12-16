# How it works

A quick tour of what actually happens when you run a mission, so the rest of the
docs make sense.

## The pieces

Every drone in this setup is really **two programs talking over the network**:

1. **ArduPilot SITL** - the real ArduCopter firmware compiled to run on your PC
   instead of a flight board. This is the "brain": it reads sensors and decides how
   fast each motor should spin.
2. **The physics** - either ArduPilot's own built-in model, or **Gazebo** when you
   pass `--gazebo`. This is the "world": given the motor commands, it works out how
   the drone moves and what its sensors feel.

They exchange data every physics step: brain sends motor commands, world sends back
sensor readings. When they wait for each other each step, that's **lock-step** (the
default here). Lock-step keeps the simulation deterministic - it's important later.

On top of that, each SITL instance exposes a **MAVLink** connection (the standard
drone messaging protocol). A small **MAVProxy** process per drone forwards that to a
UDP port, and our Python controller connects to all of them with `pymavlink`.

```
                       ┌────────── one per drone ──────────┐
  Python controller ── MAVProxy (UDP) ── ArduPilot SITL ── Gazebo plugin
     (pymavlink)                             (TCP 5760+10i)   (UDP 9002+10i)
                                                                  │
                                                       one shared Gazebo world
```

## What a run does, step by step

Everything below is in `src/ardupilot_fleet/`:

1. **Plan** (`planning.py`) - turns your prompts into spawn offsets (a grid for
   `auto`) and a home-relative waypoint route. Writes a swarm file.
2. **Build the world** (`gazebo.py`) - for `--gazebo`, generates one Iris model per
   drone from the stock model, each with its own physics port (`9002 + 10*i`), and
   drops them into a copy of the runway world at their grid poses.
3. **Launch SITL** (`sitl.py`) - one `sim_vehicle.py` with `-n N --swarm`, so you get
   N autopilots with system IDs 1..N, each on TCP `5760 + 10*i`. Then one MAVProxy
   per drone bridging TCP → UDP.
4. **Connect** (`fleet.py`, `connection.py`) - opens every MAVProxy UDP output and
   waits for a heartbeat from each, mapping system IDs to drones.
5. **Fly the mission** (`mission.py`, `control.py`):
  - wait for GPS fix and EKF on all drones,
  - confirm every drone's GPS home is actually distinct (refuse to arm if two
     drones think they're in the same spot),
  - arm, take off the whole fleet to 4 m,
  - fly each waypoint (home-relative), hover, return home,
  - `LAND` and wait for every drone to disarm.
6. **Clean up** - stop SITL and MAVProxy even on error. Gazebo is left open.

## Why "same world" matters (and why it's hard)

All N drones live in **one Gazebo world served by one physics thread**. That's what
lets them see and interact in a shared space - but it's also the bottleneck. That
single thread services the drones one after another every step, which is fine for a
few drones and becomes the limiting factor around 15-20. The whole story is in
[docs/03](03-scaling-and-performance.md) and [docs/04](04-root-cause-and-fixes.md).

## Port map (handy when debugging)

| Thing | Port for drone *i* (0-indexed) |
|-------|-------------------------------|
| SITL MAVLink (TCP) | `5760 + 10*i` |
| MAVProxy output (UDP) | `14550 + 10*i` |
| Gazebo ↔ ArduPilot FDM (UDP) | `9002 + 10*i` |
