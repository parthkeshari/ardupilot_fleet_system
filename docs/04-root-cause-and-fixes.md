# The thrust-loss problem (and the two fixes)

This is the short, readable version. The blow-by-blow with every log query is in
[`report.md`](../report.md) at the repo root.

## The symptom

At 3 drones, perfect. At **15-20 drones in one Gazebo world**, some drones throw
`AP: Potential Thrust Loss (N)` and then **drop out of the sky and get disarmed in
mid-air**. The mission never finishes because those drones never reach the waypoint.

<!-- TODO: video of the failure - a drone wobbling and dropping -->
<!-- ![drone dropping](media/thrust_loss_drop.gif) -->

## What I expected vs what it was

My first guess (and the warning's own wording) was a motor/thrust fault. It isn't.
Reading the flight logs (`build/run_data/<i>/logs/*.BIN`) painted a clear picture:

- The drone **hovers fine at 4 m** for a second or two.
- Then its **gyro starts oscillating** (body-rate 2-5 rad/s) while it stays roughly
  level - a fast shake, not a tip-over.
- The motors **split** to fight the shake (one near full, the opposite near idle),
  so the *average* thrust drops to ~60% even though the commanded throttle is 1.0.
- With not enough average lift, the drone **sinks at "full throttle."** ArduPilot
  reads "full throttle + descending" as a lost motor, and the crash detector
  eventually **disarms it in the air.**

So `Potential Thrust Loss` is the *last* link in a chain, not the cause.

## Why it happens (the actual cause)

A few facts from the logs rule out the obvious suspects and point at one thing:

- The autopilot's control loop runs **perfectly (250 Hz, no overruns)** even on
  drones that fall → it's **not** the autopilot being starved of CPU.
- No collision (no impact spike, the drones stay level), and vibration only spikes
  *after* ground contact → not a crash, not vibration.
- The Gazebo console shows the physics repeatedly falling behind
  (`No JSON sensor message received, resending servos`) → the simulator can't keep
  up.
- It's **probabilistic**: a 20-drone run lost 2-3 drones, a 12-drone run lost 5,
  different drones each time → not a clean "too many" cutoff, but a timing-sensitive
  flare-up.

Put together: **one Gazebo physics thread can't keep ~20 drones in lock-step in
real time on this machine.** The autopilots stay healthy; the *world* falls behind,
the two sides drift out of sync, and ragged timing is exactly what makes a quad
wobble. Some drones get unlucky with timing and tip into the oscillation.

> **One line:** it's a simulator performance / synchronization limit of running too
> many full-fidelity drones in one physics world on one PC - not a flight-code bug
> and not a tunable parameter.

One more thing worth being honest about: it's **not a clean cutoff**. In measured
runs, 15 and 20 drones sometimes complete *perfectly*, and 10 drones sometimes lose
several - same command, different luck. What separates a good run from a bad one is
**how busy the machine is at that moment**: every clean run happened at low system
load, every failure happened when the machine was loaded (often from a leftover
Gazebo server from a previous run hogging a core). See
[docs/03](03-scaling-and-performance.md) for the five measured runs. The practical
upshot: **close Gazebo between runs and keep the machine quiet** and your odds jump;
for guaranteed reliability you need the architectural fix in
[docs/05](05-going-bigger.md).

## The two fixes that shipped

Neither fully solves 20-in-one-world (nothing at the config level does), but both are
correct and they clean up the worst of it:

### 1. Turn off the thrust-loss check for Gazebo runs
`cli.py` now sets `FLIGHT_OPTIONS = 1` (bit 0 = `DISABLE_THRUST_LOSS_CHECK`) whenever
`--gazebo` is used. Simulated motors never actually fail, so this check only ever
fires as a false positive - and when it fires it engages a "thrust boost" that
*degrades* a healthy quad and can turn a brief dip into a crash-disarm.
**Measured: `Potential Thrust Loss` events went from 128 to 0.**

### 2. Make Gazebo wait instead of feeding stale data
`gazebo.py` raises the plugin's `connectionTimeoutMaxCount` from the stock **5
(~50 ms)** to **1000** on every drone model. With the old value, a drone that got
briefly descheduled under load was sent a **stale, re-used sensor frame**, which
jittered its estimator. Now Gazebo simply waits for the lagging drone.
**Measured: frame-resends dropped to ~0.**

## Things I tried that did NOT work (so you don't repeat them)

| Tried | Result |
|-------|--------|
| Headless (no GUI) | Still fell - rendering isn't the load |
| Lock-step timeout 5 → 1000 | Clean frames, but drones still sank |
| Disable thrust-loss | No more false alarms, but drones still sank |
| `ATC_RAT_*_SMAX = 150` (slew limiter) | No change |
| Gyro + D-term filtering | Worse - every drone bounced |
| Coarser step `0.008` | Broke arming (loop rate too low to fly) |
| Fewer drones (12) | Still lost 5/12 - it's probabilistic |

The pattern is consistent: parameters can't fix a timing/throughput problem.

## Where to go from here

The real cure is architectural. See [docs/05 - Going bigger](05-going-bigger.md).
