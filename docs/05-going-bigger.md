# Going bigger (past ~20 drones in one world)

[docs/04](04-root-cause-and-fixes.md) showed the ceiling: one Gazebo physics thread
serving all the drones, one after another, can't stay in sync past ~15-20 on a
single machine. Parameters won't move that. Here are the options that actually will,
roughly in order of how well they fit a laptop with a strong CPU and a small GPU.

## Why the obvious knobs don't help

A couple of ideas come up every time, so here's why they're dead ends:

- **"Just use a bigger physics step so the compute time matches real time."**
  It would run at real-time speed, but a big step means the autopilot only adjusts
  the motors ~50-60 times a second, and a quadcopter needs 100-400 to stay upright.
  It stops wobbling from lag and starts wobbling from coarse control. We tested an
  8 ms step and the drones couldn't even arm.
- **"Use the GPU instead of the CPU."**
  Gazebo's physics engine (DART) runs on the CPU, and the 20 autopilots are CPU
  programs. A GPU accelerates *rendering* and massively-parallel math - neither is
  the bottleneck here. We confirmed this: running headless (no rendering at all)
  still failed.
- **"Switch to Gymnasium."**
  Gymnasium is an interface for reinforcement-learning environments, not a physics
  engine. It changes nothing about the simulation speed.

## Update: what I tried after writing this

I never built the threaded plugin. While measuring, I sampled the main Gazebo thread
during a 20 drone headless run and it was at 99.9% CPU, not waiting. So the time is
going into computing (physics, sensors, scene), and overlapping the waits would not
fix it. The idea below is probably wrong, so read it as a record, not a plan.

What I did instead:

- Switched the physics engine: skysim and a MuJoCo bridge both held 20 and 40 drones
  ([docs/06](06-other-physics-backends.md)).
- Tried making Gazebo cheaper. Swapping the detailed collision meshes for four foot
  spheres took the real-time factor from about 0.5 to about 1.0 at 20 drones, and 20,
  30 and 40 drone runs then completed. A single box or ball as collision was worse.
  Removing more (joint-state publisher, runway ground, shadows) made flights worse
  again, for reasons I did not find.
- The Gazebo window itself hurt: the same 20 drone run completed headless but had
  crashes with the window open.

## Option 1 - Multi-thread the Gazebo plugin (original idea, probably not the fix)

Right now the `ardupilot_gazebo` plugin services drones in a line each physics step:
drone 1 → wait → drone 2 → wait → … (~0.85 ms each, ≈17 ms for 20 drones). The fix is
to let those waits **happen at the same time on different CPU cores**.

**The idea:** give each drone's plugin instance its own background receiver thread
that listens for that drone's motor commands continuously. The physics thread then
only checks a per-drone "ready" flag instead of blocking in line. Because the 20
threads run in parallel, total wait drops from ~sum (17 ms) toward ~max (1-2 ms).

**Where:** `~/ardupilot_sitl/gz_ws/src/ardupilot_gazebo/src/ArduPilotPlugin.cc`
(the blocking `while (!ReceiveServoPacket())` loop, and `ReceiveServoPacket`). The
tricky part is keeping lock-step correct - only step physics frame *N* once *every*
drone's frame-*N* command is in (the code already tracks `fcu_frame_count`).

**Cost:** real C++ concurrency work + a plugin rebuild, then re-test. **Payoff:** 20+
drones in one world, much closer to real time, on your current CPU. No new hardware.

## Option 2 - Run fewer drones per world

Cheapest of all. On this machine the *reliable* number in one world is low and varies
run to run (roughly 6-12). Fine if your scenario doesn't truly need 20.

## Option 3 - A GPU-parallel simulator (for large swarms, 50-1000+)

If you genuinely need big swarms, this is where the field actually goes:

- **NVIDIA Isaac Sim + Pegasus Simulator** - physics on the GPU (PhysX), supports
  ArduPilot/PX4, scales to hundreds. **But** it needs ≥8 GB VRAM and ≥16 GB RAM; an
  RTX 3050 laptop (4-6 GB VRAM) is below the floor. Right answer for a workstation
  with a real GPU, not a 3050 laptop.
- **Flightmare**, **Isaac Gym / Isaac Lab**, **gym-pybullet-drones** - all simulate
  many quads fast, but with **simplified dynamics** and usually **not the full
  ArduPilot firmware**. Great for swarm-AI research, not for flying real ArduPilot
  logic.

There is no drop-in, multi-threaded `ardupilot_gazebo` replacement that I'm aware of -
the community's answer to "many drones" is almost always one of the above, not
twenty full ArduPilot+Gazebo drones in one world on one box.

## How real large swarms actually dodge this

Worth knowing, because it explains why your case is specifically hard:

- **Real drone light-shows / swarms (hundreds-thousands):** these are *real* drones.
  Each has its own flight controller and reality computes the physics for free, in
  parallel. No single simulator thread exists.
- **Big simulated swarms for AI:** GPU simulators with simplified physics - scale over
  fidelity.
- **Distributed hardware-in-the-loop:** spread the fleet across many computers, a few
  full-fidelity drones each.

Your setup is the one case that concentrates *everything* - full physics plus full
autopilots - onto one physics thread on one laptop. That's why 20 is the wall.

## Hardware, concretely

The honest version of "what do I need," depending on the path above:

| Goal | CPU | RAM | GPU |
|------|-----|-----|-----|
| Stay single-thread Gazebo (as-is) | fastest *single-core* you can get | 32 GB | not used |
| Gazebo + multi-threaded plugin (Opt. 1) | many cores **and** good single-core (12-16+ cores) | 32 GB | not used |
| GPU swarm, Isaac Sim (Opt. 3) | mid-range is fine | 32-64 GB | RTX 4080/4090/A6000, **16-24 GB VRAM** |

Key point: a "better CPU" alone only buys a few more drones on the single-thread path,
because one core does all the physics. The cheap, high-impact move on this laptop is
**going to 32 GB RAM**; the real unlock is the **software** (Option 1).
