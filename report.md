# ArduPilot Fleet Mission - Investigation Report: "Drones fall at 15-20"

Workspace: `/home/parth/ardupilot_fleet_ws` - an ArduPilot multi-drone SITL fleet
mission workspace (Python). It launches N copies of ArduCopter SITL via
`sim_vehicle.py`, optionally with Gazebo Harmonic physics, connects to each over
MAVLink (pymavlink), arms them, flies a mission, and lands them.

---

## 1. The problem

At **15-20 drones** in a single Gazebo world, some drones get
`AP: Potential Thrust Loss (N)` warnings, then **sink out of the sky at full
throttle and get disarmed mid-air** (crash check), so the mission never
completes. At 3 drones everything is fine.

This report documents the investigation, the root cause, what was changed, what
did **not** work (and why), and the realistic options to actually get 20 drones
flying in one world.

---

## 2. Environment

- Linux, 16 logical cores, ~15 GB RAM, RTX 3050 laptop GPU (4-6 GB VRAM).
- Python venv: `~/ardupilot_sitl/venv` (run scripts with `~/ardupilot_sitl/venv/bin/python`).
- ArduPilot source/build: `~/ardupilot_sitl` (`ARDUPILOT_HOME`, defaults to `~/ardupilot_sitl`).
- Gazebo plugin: `~/ardupilot_sitl/gz_ws/src/ardupilot_gazebo`.
- `perf`/`gdb` profiling blocked (`perf_event_paranoid=4`, `ptrace_scope=1`).

### How to run (20-drone Gazebo)
```
python scripts/run_fleet_mission.py --count 20 --gazebo --step-size 0.004 --skip-ins-check --wipe
# add --headless to drop the GUI. Prompts: auto / 1 / forward / 5
```

---

## 3. Root cause (one-paragraph summary)

The drones are **not** suffering a real motor failure. Each drone takes off and
hovers perfectly at 4 m for 1-2 s, then a **high-frequency roll/pitch
oscillation** develops (body-rate 2-5 rad/s) while the vehicle stays roughly
level. The rate controller burns the motor mix fighting that shake (motors split,
e.g. one at ~1949 µs and the opposite at ~1150 µs), so the **average thrust is
only ~60 % even when commanded throttle is 1.0** - the drone sinks at "full
throttle." ArduPilot reads "full throttle + descending" as a lost motor
(`THRUST_LOSS_CHECK`), and its crash detector eventually **disarms it in the
air**. The oscillation is **load/timing-induced**: it appears when many drones
share the **single Gazebo physics thread** and the autopilot↔physics exchange
loses real-time synchronisation under contention. It is **probabilistic** - a
different subset of drones fails each run.

> **Plain-language version (for a professor):**
> Each drone is two programs - the autopilot "brain" (ArduPilot) and the physics
> "world" (Gazebo) - that must stay in lock-step. One Gazebo physics thread
> servicing ~20 drones one-at-a-time on 16 cores can't keep every drone perfectly
> in sync in real time; the out-of-sync drones develop a control jitter that eats
> their lift, so they sink at full throttle and the autopilot shuts them off.
> It is a **simulation performance / synchronisation limit of running too many
> drones in one physics world on one machine**, not a flight-code bug or a
> tunable parameter.

---

## 4. Evidence (how the root cause was established, from flight logs)

Logs are per-instance `.BIN` under `build/run_data/<i>/logs/`. Decoded with
pymavlink. Key observations on crashed vs healthy drones:

- **Autopilot loop is healthy on drones that fall.** `PM` logs show
  `SCHED_LOOP_RATE = 250 Hz` achieved, ~1 long loop, 0 % overload - so it is
  **not** CPU starvation of the autopilot itself.
- **Sink at full throttle.** `CTUN` shows a clean 4 m hover (throttle ~0.42),
  then throttle → 1.0 while altitude drops 4 m → ground in ~2 s.
- **Motor mix splits.** `RCOU` shows motors driven apart (≈1949 / 1150 µs) →
  average thrust well below what a climb needs → the "full-throttle descent."
- **Attitude stays near-level; gyro oscillates.** `ATT` roll/pitch stay within
  ±7-11° while `IMU` gyro magnitude oscillates 2-5 rad/s → a **rate-loop
  oscillation**, *not* a tumble and *not* a collision (no tilt, no impulse).
- **Vibration is a symptom, not the trigger.** `VIBE` on crashed drones only
  spikes (to ~54) *after* ground contact; before the sink it is ~1-2, same as
  healthy drones.
- **No collision.** Inter-drone separation never dropped into contact range.
- **Gazebo/SITL de-sync under load.** The Gazebo console shows repeated
  `No JSON sensor message received, resending servos` (SITL waited >1 s for the
  physics) and lock-step waits - i.e. the single physics thread falling behind.
- **It is probabilistic, not a fixed cliff.** A 20-drone run lost 2-3 drones; a
  12-drone run lost 5; different drones each time.

---

## 5. What was changed (kept - correct, but not a complete fix)

Two changes are genuine, defensible improvements and remain in the code:

### 5a. `cli.py` - disable the thrust-loss check for Gazebo runs
```python
extra_params['FLIGHT_OPTIONS'] = 1   # bit 0 = DISABLE_THRUST_LOSS_CHECK
```
**Why:** simulated motors never actually fail, so `THRUST_LOSS_CHECK` only ever
fires as a false positive here - and when it fires it engages `thrust_boost`,
which degrades a healthy quad and can turn a transient dip into a crash-disarm.
**Measured effect:** `Potential Thrust Loss` events went **128 → 0**.

### 5b. `gazebo.py` - raise the lock-step timeout on every model
```python
LOCKSTEP_TIMEOUT_COUNT = 1000   # was 5 (~50 ms) in the stock model.sdf
# written into each per-drone model.sdf as <connectionTimeoutMaxCount>
```
**Why:** with the stock value (5 ≈ 50 ms) a drone that is briefly descheduled
under load gets a **stale FDM frame re-sent**, jittering its sensor stream. The
large value makes Gazebo *wait* for the lagging drone instead of corrupting it.
**Measured effect:** frame-resends dropped to ~0.

> These two **remove the false alarms and clean up the frame stream**, but they
> do **not** stop the underlying oscillation - drones still sink (silently now).

---

## 6. What did NOT work (so it isn't retried)

| Attempt | Hypothesis | Result |
|---|---|---|
| Headless (no GUI) | GUI rendering was the load | Still crashed - GUI is not the cause |
| `connectionTimeoutMaxCount` 5→1000 | Stale resend frames caused jitter | Resends ~0, **still sank** |
| `FLIGHT_OPTIONS=1` | Thrust-loss boost caused the fall | Thrust-loss 128→0, **still sank** |
| `ATC_RAT_*_SMAX=150` (slew limiter) | Damp the oscillation | **No change** |
| Gyro + D-term filters (`INS_GYRO_FILTER=10`, `FLTD/FLTT=10`) | Filter the oscillation | **Worse** - all drones bounced, none held 4 m |
| Coarser step `0.008` (loop 100 Hz) | Halve the physics-thread workload | **Broke arming** - nobody took off |
| Fewer drones (12) | Simple capacity limit | Still lost 5/12 - it is probabilistic, not a clean cutoff |

**Conclusion:** no config/parameter change fixes it, because the trigger is
**autopilot↔Gazebo timing under contention on one physics thread**, not a
flight-tuning value.

---

## 7. Why a GPU / Gymnasium / MuJoCo / Isaac don't trivially apply

- **GPU:** the bottleneck is sequential CPU physics + 20 separate autopilot
  processes + message passing - none are GPU work. Confirmed by headless (no
  rendering) still failing. A GPU accelerates rendering/parallel math, not this.
- **Gymnasium:** it is an RL *interface*, not a physics engine - changes nothing.
- **MuJoCo:** a genuinely faster engine that *could* hold 20 in one world, but
  ArduPilot has **no off-the-shelf MuJoCo bridge** - it would need a custom JSON
  FDM bridge (multi-week project).
- **NVIDIA Isaac Sim + Pegasus:** the right platform for big GPU swarms and it
  supports ArduPilot/PX4 - **but** it needs ≥8 GB VRAM and ≥16 GB RAM. This
  laptop (RTX 3050, ~4-6 GB VRAM; ~15 GB RAM) is **below minimum**, so a
  20-drone Isaac world would stutter/OOM. Not recommended on this hardware.

---

## 8. Realistic ways to actually fly 20 in one world

Ordered by fit for this laptop (strong CPU, small GPU):

1. **Multi-threaded Gazebo plugin (recommended, keeps one world).**
   Today, inside each physics tick the `ArduPilotPlugin` services drones *in a
   line*: drone 1 → wait → drone 2 → wait → … (~0.85 ms *each*, ≈17 ms/tick for
   20). Give **each plugin instance its own background receiver thread** so the
   20 waits **overlap on different CPU cores**; the physics thread then only
   blocks on a per-drone condition variable that is usually already satisfied.
   Total wait collapses from ~sum (17 ms) toward ~max (1-2 ms).
  - Files: `~/ardupilot_sitl/gz_ws/src/ardupilot_gazebo/src/ArduPilotPlugin.cc`
     (`PreUpdate` blocking loop ~line 1338, `ReceiveServoPacket` ~1609).
  - Must preserve lock-step: only step frame *N* once **all** drones' frame-*N*
     command is in (track `fcu_frame_count`). Delicate C++ concurrency work +
     rebuild (`colcon`/`cmake` in `gz_ws`), then re-test.
2. **Run fewer drones.** Even 12 lost 5 here, so the *reliable* count on this
   box is low and run-to-run variable (~6-8). Cheap but limited.
3. **Different engine / hardware:** MuJoCo-with-custom-bridge (same world,
   faster, big effort) or a bigger-GPU machine for Isaac Sim + Pegasus.

---

## 9. Relation to the Intelligent-Quads swarm tutorials

Referenced:
- `iq_tutorials/docs/swarming_ardupilot.md`
- `iq_tutorials/docs/multi_mavros_drones.md`

What they show (and how it maps to this workspace):
- **Same single-world architecture we already use.** One SITL instance per drone
  (`sim_vehicle.py -I0/-I1/…`), each ArduPilot↔Gazebo pair on its own **FDM UDP
  port pair incremented by 10** (`9002/9003`, `9012/9013`, …), all drone models
  added to one `runway.world`, each with a unique `SYSID_THISMAV`. Our
  `gazebo.py` already does exactly this (per-drone `model.sdf` copies with
  `fdm_port_in = 9002 + 10*i`), and `sitl.py` uses one `sim_vehicle.py -n N
  --swarm` which is equivalent.
- **Control layer:** the tutorials drive the fleet through **MAVROS** (one
  namespaced `mavros_node` per drone, `fcu_url=udp://…:14551@14555` stepping by
  10, `target_system_id` 1..N) instead of our pymavlink. Useful **only if** you
  want ROS integration - it does not change performance.
- **Important:** these tutorials demonstrate **2-3 drones**. They use the **same
  one-physics-thread Gazebo world**, so at 20 drones they hit the **same
  bottleneck** described here. They are the right reference for the
  *connection/control plumbing*, **not** a scaling fix.

Takeaway: our setup already follows the IQ pattern correctly; the path to 20 is
the **multi-threaded plugin** (§8.1), not a different connection scheme.

---

## 10. How to reproduce / score a run

```bash
# run (headless), capture console:
printf 'auto\n1\nforward\n5\n' | ~/ardupilot_sitl/venv/bin/python \
  scripts/run_fleet_mission.py --count 20 --gazebo --headless --step-size 0.004 --skip-ins-check --wipe

# score fresh logs: counts THRUST_LOSS (ERR subsys 25) and CRASH (ERR subsys 12)
#   args: <unix-epoch-cutoff> <drone-count>   (see build/run_data/<i>/logs/*.BIN)
```
A scoring script used during the investigation lives in the session tmp dir; it
reads each drone's newest `.BIN`, counts `ERR` subsystems 25 (thrust loss) and 12
(crash), and reports min altitude after takeoff.

---

## 11. Operational constraints (keep in mind)

- Each mission **leaves Gazebo running** on purpose (`cli.py` prints "Gazebo is
  still open"). **Close it before the next run**, or a second Gazebo binds the
  same FDM ports (9002+) and corrupts the flight. Kill by PID:
  `for p in $(pgrep -f 'gz sim -v4'); do kill -9 $p; done`.
- `--daemon` MAVProxy re-forks out of its process group, so `stop_fleet_processes`
  (`killpg`) does **not** reap them - orphan MAVProxy accumulate across runs.
  They are light (~2 % CPU total) but clutter; clean with an anchored pattern.
- Clean up SITL/Gazebo after a run (stale listeners on 5760+10i / FDM 9002+10i
  block the next launch). `check_sitl_ports()` refuses to start over stale ports.
- Use anchored kill patterns (`pkill -9 -x arducopter`), never a loose
  `pkill -f sim_vehicle.py`.

---

## 12. Current state

- `cli.py` and `gazebo.py` carry the two kept fixes (§5). Thrust-loss false
  alarms are gone; lock-step frames are clean.
- The underlying load-induced oscillation remains for large fleets in one world -
  the fix for that is architectural (§8.1 multi-threaded plugin), not config.

### Measured runs after the fixes (10 / 15 / 20, live desktop with GUI)

Baseline RAM before launch: **7.9 GB**. "Fleet RAM" is added on top. Load is the
1-min average of 16 logical cores. Crash/thrust-loss are `ERR` subsystems 12/25 in
each drone's `.BIN`.

| Drones | Outcome | Fleet RAM | load med/peak (of 16) | duration | crashes | thrust-loss |
|:--:|--|:--:|:--:|:--:|:--:|:--:|
| 10 | flew, no crashes | +2.1 GB | 2.8 / 6.5 | ~208 s | 0 | 0 |
| 15 | flew, no crashes | +2.7 GB | 3.4 / 7.2 | ~349 s | 0 | 0 |
| 20 | **"no link" - never armed, aborted** | +3.4 GB | 3.1 / 4.8 | ~91 s | - | - |

**Two distinct walls.** 10 and 15 drones flew with zero crashes and zero thrust-loss
- the §5 fixes held. 20 failed in a *different* way: the 20 SITL processes launched
(all alive ~91 s in the sampler) but the fleet controller couldn't get a MAVLink
heartbeat from every one before its connect timeout, so it never sent arm+takeoff.
Nothing armed, so **no new flight logs were written** - that's "no link." It's a
*startup-fan-out* bottleneck, not a flight-physics one.

Key reads:
- **Thrust-loss false alarms are gone** (0 across all flying drones; a pre-fix
  20-run logged 128).
- **RAM and total CPU are not the limit** - the fleet adds ~3 GB and the box sits at
  ~3 of 16 cores. The wall is one saturated physics core while the rest idle
  (autopilots mostly *wait* in lock-step). Direct argument for §8.1.
- **Stochastic/load-driven, not a hard count.** Same count, different runs, different
  outcomes; an earlier headless sweep even had 15 complete while 10 failed, purely
  because the machine was quieter. What predicts success is machine busyness, not
  fleet size.
- **The 20-drone startup wall** is addressable short of §8.1: stagger the launch or
  raise the connect/heartbeat timeout, and always clear leftover Gazebo/MAVProxy
  before launching so the startup storm isn't worse than it needs to be.

Practical guidance until §8.1 lands: clear leftover processes and close Gazebo
between runs, keep the machine quiet, and expect to retry a run.

---

## Appendix A - questions that came up, answered

**"Can't we just set the physics step to ~17 ms so compute time matches real time?"**
It would run at ~1× speed, but a 17 ms step means the autopilot adjusts the motors
only ~59 times/second. A quadcopter needs 100-400 Hz to hold attitude, so it would
tip over from coarse control instead of from lag. We tested an 8 ms step (125 Hz)
and the drones couldn't even arm. The step size is boxed in: too small = too slow,
too big = can't fly.

**"Use the GPU instead of the CPU?"**
No help here. Gazebo's physics engine (DART) is CPU-only, and the 20 autopilots are
CPU processes - neither is GPU work. A GPU accelerates rendering and massively
parallel math. Confirmed by running headless (zero rendering): still failed.

**"Does Gymnasium or MuJoCo help?"**
Gymnasium is an RL *interface*, not a physics engine - it changes nothing. MuJoCo is
a genuinely faster engine that *could* hold 20 in one world, but ArduPilot has no
off-the-shelf MuJoCo bridge; you'd build a custom JSON FDM bridge (multi-week job).

**"Is there a ready-made open-source plugin? Others must have hit this."**
No drop-in multi-threaded `ardupilot_gazebo` replacement that I know of. The
community's answer to "many drones" is almost always a different tool - Flightmare,
Isaac Gym/Lab, gym-pybullet-drones (all simplified dynamics, often not ArduPilot),
or Isaac Sim + Pegasus on a big GPU - not 20 full ArduPilot+Gazebo drones in one
world on a laptop.

## Appendix B - how real large swarms avoid this

- **Real drone swarms (hundreds-thousands):** each drone is real hardware with its
  own flight controller, and reality computes the physics in parallel for free.
  There is no single simulator thread.
- **Large simulated swarms for AI:** GPU simulators with simplified physics - they
  trade fidelity for scale.
- **Distributed hardware-in-the-loop:** spread the fleet across many computers, a
  few full-fidelity drones each.

This setup is the hard case: full physics *and* full autopilots concentrated on one
physics thread on one machine.

## Appendix C - hardware guidance

| Goal | CPU | RAM | GPU |
|------|-----|-----|-----|
| Single-thread Gazebo as-is | fastest single-core available | 32 GB | not used |
| Gazebo + multi-threaded plugin (§8.1) | 12-16+ cores, good single-core | 32 GB | not used |
| GPU swarm (Isaac Sim + Pegasus) | mid-range fine | 32-64 GB | RTX 4080/4090/A6000, 16-24 GB VRAM |

A faster CPU alone only buys a few more drones on the single-thread path (one core
does all the physics). On this laptop the cheap high-impact move is **32 GB RAM**;
the real unlock is the **multi-threaded plugin**.

> This material is also written up for the repo's readers in
> `docs/03-scaling-and-performance.md`, `docs/04-root-cause-and-fixes.md`, and
> `docs/05-going-bigger.md`.
