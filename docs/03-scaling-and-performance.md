# Scaling & performance

How the simulation behaves as the fleet grows, on one machine, in one Gazebo world.
These are real measured runs, not estimates - but read the big caveat first,
because the headline result surprised me.

## Test machine

- CPU: Intel Core i5 (14th-gen HX), 16 logical cores
- RAM: ~15 GB (≈8.4 GB already used by the desktop - Chrome, VS Code, etc.)
- GPU: RTX 3050 laptop (not the bottleneck - see [docs/05](05-going-bigger.md))
- Gazebo Harmonic, lock-step on, `--step-size 0.004`, both fixes from
  [docs/04](04-root-cause-and-fixes.md) applied. These three runs were done on the
  live desktop with the GUI and the usual apps (Chrome, VS Code) open - which is why
  the baseline RAM sits near 8 GB and the load numbers run a little hot.

## The numbers (my own 10 / 15 / 20 runs)

Baseline RAM in use before launching anything: **7.9 GB**. "Fleet RAM added" is on
top of that. Load is the 1-minute average out of 16 logical cores. Crash and
thrust-loss counts come straight from the `ERR` records in each drone's `.BIN` log.

| Drones | Outcome | Fleet RAM added | Load median / peak (of 16) | Duration | Crashes | Thrust-loss |
|:------:|---------|:---------------:|:--------------------------:|:--------:|:-------:|:-----------:|
| 10 | ✅ flew, no crashes | +2.1 GB | 2.8 / 6.5 | ~208 s | 0 | 0 |
| 15 | ✅ flew, no crashes | +2.7 GB | 3.4 / 7.2 | ~349 s | 0 | 0 |
| 20 | ⚠️ **"no link" - never armed** | +3.4 GB | 3.1 / 4.8 | ~91 s (I aborted it) | - | - |

(3 drones isn't in the table because it has always completed cleanly for me; it's
comfortably below the trouble zone.)

## Two different walls, not one

The thing that surprised me is that **10 and 15 drones flew with zero crashes and
zero thrust-loss events** - the fixes in [docs/04](04-root-cause-and-fixes.md) did
their job. But 20 drones failed in a completely *different* way than 10 or 15 ever
did, and it's worth being precise about it:

- At **10-15 drones** the risk (before the fixes) was *in-flight*: a drone would
  oscillate under lock-step lag, the thrust-loss check would misfire, and it would
  crash-disarm. With the fixes applied, that didn't happen in these runs.
- At **20 drones** the run never even got that far. The 20 autopilot processes
  launched (the sampler saw all 20 alive for ~91 s), but the fleet controller could
  not establish a MAVLink link to every one of them before its connect timeout - so
  it never sent the arm-and-takeoff command. **Nothing armed, so not a single new
  flight log was written.** That's what "no link" means: a *startup* failure, not a
  flight failure. See the dedicated section below.

So there isn't one clean cutoff. There's an in-flight wall (handled by docs/04) and,
above it, a second **startup wall** that shows up as "no link."

## What the numbers actually say

**1. Thrust-loss false alarms are gone.** Zero across all the flying drones (10 and
15), thanks to the fix in [docs/04](04-root-cause-and-fixes.md). Before the fix a
20-drone run logged 128 of them.

**2. The machine is mostly idle - RAM and total CPU are *not* the limit.**
Even at 20 drones the fleet only adds ~3 GB of RAM, and the median load is about 3
cores out of 16. Most of the CPU sits idle. That's because in lock-step every
autopilot spends most of its time *waiting* on the one Gazebo physics thread. So the
wall isn't "not enough resources" - it's **one saturated physics core while the rest
do nothing.** (This is exactly why the multi-threaded-plugin fix in
[docs/05](05-going-bigger.md) is the right lever, and why a faster CPU barely helps.)

**3. Duration grows fast with fleet size.** 10 drones ran ~208 s and 15 ran ~349 s
end to end. These are generous - they include the launcher leaving Gazebo and the
autopilots up after the mission, and some drones straggle to their waypoints under
load rather than finishing crisply. The simulation runs well under real time in this
range because of that single physics thread.

**4. The result is stochastic.** Don't read the table as "20 is a hard limit." The
same command at the same count can come out differently run to run, because what
really drives it is **how busy the machine is at that moment**, not the fleet size.
An earlier headless sweep made this vivid: in that batch 15 drones completed cleanly
while 10 drones failed *twice* - more drones did better, purely because the machine
happened to be quieter. A busy box makes drones struggle; a quiet one lets them fly.

## About the 20-drone "no link"

This is worth understanding because it's a real second bottleneck, separate from the
flight physics.

When you launch N drones, the launcher starts, almost simultaneously: N copies of the
ArduPilot SITL binary, N MAVProxy bridges, and one Gazebo world with N model plugins -
then the fleet controller tries to open a MAVLink connection to each drone and wait
for a heartbeat. At 20, all of that startup work piles onto the machine at once while
the single physics thread is already saturated. Some of the MAVLink links don't come
up before the controller's heartbeat wait times out, and you see **"no link."**
Because no drone received an arm command, no drone armed, and ArduPilot only starts
writing a `.BIN` flight log *on arming* - which is exactly why this run left no new
logs behind.

In short: the drones were fine, the physics was fine - the **fan-out at launch** was
the problem. Things that help:

- **Close Gazebo and kill leftover processes before the run** (see below). A stale
  Gazebo server or orphaned MAVProxy from a previous run makes the startup storm
  worse.
- **Stagger the launch** or raise the connect/heartbeat timeout so slow links get a
  chance to come up (a small launcher change, not an architectural one).
- The architectural fix in [docs/05](05-going-bigger.md) helps here too: a physics
  thread that isn't saturated leaves headroom for 20 links to establish.

## So what should you do in practice?

Until the architectural fix lands, these raise your odds of a clean run a lot:

- **Close Gazebo between runs.** The launcher leaves it open on purpose; a leftover
  Gazebo server eats a whole core and starves the next run. This was the single
  biggest source of self-inflicted failures while I was testing.
- **Run on a quiet machine** - close Chrome/VS Code/other heavy apps during the run.
- **Expect to retry.** A given run may lose a drone or two; the next may be clean.

For *reliable* large fleets (no coin-flip), the real fix is parallelising the
physics work - see [docs/05 - Going bigger](05-going-bigger.md).

## Later runs (headless, one run each, so noisy)

| Setup | 20 drones | 30 | 40 |
|--|--|--|--|
| Gazebo, stock meshes | completed twice, but failed in other batches | failed (25 and 30) | - |
| Gazebo `--light` (foot spheres) | 4 of 5 completed | completed | completed |
| skysim | completed | - | completed |
| MuJoCo bridge | completed | - | completed |

The `--light` runs had a real-time factor near 1.0, against about 0.5 for stock. Runs
vary a lot, so these are hints, not proof. Details in [docs/05](05-going-bigger.md) and
[docs/06](06-other-physics-backends.md).

<!-- TODO: a chart of load vs outcome, or drones vs wall-time - media/scaling_chart.png -->

## Reproducing this

Run one size at a time, **closing Gazebo in between**:

```bash
printf 'auto\n1\nforward\n5\n' | python scripts/run_fleet_mission.py \
  --count 20 --gazebo --headless --step-size 0.004 --skip-ins-check --wipe
# after it finishes, before the next run:
for p in $(pgrep -f 'gz sim -v4'); do kill -9 $p; done
```

Watch resources live in another terminal with `watch -n2 'uptime; free -m | grep Mem'`.
Crashes/thrust-loss are `ERR` subsystems 12 and 25 in `build/run_data/<i>/logs/*.BIN`.
