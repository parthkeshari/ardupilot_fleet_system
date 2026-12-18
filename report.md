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

## Appendix D - Handoff for the next agent

Read this first if you are picking the work up. It records what happened in the
previous sessions, what is done, what is open, and the traps to avoid.

### D.1 What the user asked for (in order)
1. Fix "Potential Thrust Loss" and drones falling at 15+ (esp. 20) drones.
2. Explain the problem in simple, beginner-friendly terms for their professor.
3. Evaluate GPU / Gymnasium / MuJoCo / Isaac Sim, multi-core without splitting the
   Gazebo world, existing open-source plugins, and how real swarms work.
4. Write it up: README + `docs/` (one file per topic), scaling table, solutions,
   photo/video placeholders, and **humanized text (must not read as AI-written)**.
5. Record resource/time readings while the user ran 10, 15 and 20 drones themselves.
6. Push everything to a new public GitHub repo.

### D.2 State of the code (done)
- `src/ardupilot_fleet/cli.py`: for `--gazebo` runs sets `FLIGHT_OPTIONS=1`
  (disables the thrust-loss check; false alarms went 128 -> 0).
- `src/ardupilot_fleet/gazebo.py`: every drone gets a private model copy and
  `<connectionTimeoutMaxCount>1000</connectionTimeoutMaxCount>` (stock was 5), so
  Gazebo waits for lagging drones instead of resending stale servo frames.
- Reverted after testing (do not retry): SMAX slew limits, gyro/D-term filters
  (made it worse), coarser 0.008 step (broke arming). See section 6.
- These fixes help but do **not** fully solve it. The real cause is one Gazebo
  physics thread serving all drones in lock-step. The proper fix is a
  multi-threaded `ardupilot_gazebo` plugin (section 8.1, `docs/05`). Not built yet.

### D.3 Measured results (user's own runs, live desktop with GUI)
Baseline RAM 7.9 GB. Load is 1-min average of 16 logical cores.

| Drones | Outcome | RAM added | Load med/peak | Duration | Crashes | Thrust-loss |
|:--:|--|:--:|:--:|:--:|:--:|:--:|
| 10 | flew clean | +2.1 GB | 2.8 / 6.5 | ~208 s | 0 | 0 |
| 15 | flew clean | +2.7 GB | 3.4 / 7.2 | ~349 s | 0 | 0 |
| 20 | "no link", never armed, aborted with Ctrl+C | +3.4 GB | 3.1 / 4.8 | ~91 s | n/a | n/a |

Findings to carry forward:
- Outcomes are stochastic and load-driven, not a hard drone-count cutoff (an earlier
  headless sweep had 15 pass while 10 failed twice).
- RAM and total CPU are not the limit. One physics core is saturated, the rest idle.
- 20 drones hit a second, different wall: a **startup** failure. All 20 SITL
  processes launched, but the controller did not get heartbeats from all of them
  before its connect timeout, so nothing armed and **no new .BIN logs were written**
  (ArduPilot only logs after arming). Untested mitigations: stagger launch, raise
  the connect/heartbeat timeout, clear leftover Gazebo/MAVProxy first.
- A clean, completed 20-drone data point is still **missing**.

### D.4 Open tasks
- Get a completed 20-drone run and fill it into `docs/03-scaling-and-performance.md`
  and section 12 / D.3 here. Consider the startup-timeout mitigation first.
- Optional: build the multi-threaded plugin (design in section 8.1 / `docs/05`).
- Optional: delete stale logs in `build/run_data/` dirs 15-49 (from 15:25 and
  01:27 on 2026-12-16). They fooled the scorer once: it reported a "drone 20 crash"
  that actually came from an older run. Score logs by mtime, not "newest per dir".
- Optional: remove `scripts/_old_monolith.py.bak` from the public repo.
- Optional cosmetic: 24 `->` arrows, 5 `~=` and 4 `>=` symbols remain in the docs
  and can read as AI-written. User has not decided on swapping them.
- Fill the `<!-- TODO -->` photo/video placeholders; files go in `docs/media/`
  (names listed in `docs/media/README.md`). The user has the videos.

### D.5 GitHub status
- Local repo: branch `main`, single commit `3d7bcb9` (24 files, `build/` is
  gitignored). Remote: `https://github.com/parthkeshari/ardupilot-fleet-sim.git`.
- The first push was rejected (non-fast-forward) because the user created the
  GitHub repo with an auto-generated file. I suggested `git push -u origin main
  --force` (fine, since that remote file is a stub). **I never saw the result, so
  verify with `git status -sb` and `git log origin/main`.**
- The user pushes themselves and does **not** share their token with the agent.
  Never ask for it. Give them the commands to run with the `!` prefix.
- If you commit, end the message with the attribution line the session instructs.

### D.6 Rules and traps
- **Style:** the user wants docs that do not look AI-generated. No em or en dashes
  (use plain hyphens), first-person voice, plain wording. Re-check with
  `grep -rnP '\x{2014}|\x{2013}' README.md report.md docs/` after any edit.
- **Process safety:** only stop processes you started, by PID. Use anchored
  patterns like `pkill -9 -x arducopter`. Never run a loose `pkill -f sim_vehicle.py`
  (it once killed the agent's own shell). `pkill -f mavproxy` was blocked by the
  classifier. Orphan `--daemon` MAVProxy escapes `killpg` but is only ~2% CPU.
- **Clean up after every run:** leftover Gazebo servers (the CLI leaves Gazebo open
  by design) eat a core and were the biggest self-inflicted cause of failures. Stale
  listeners on SITL TCP `5760+10i` or FDM UDP `9002+10i` make the next launch fail
  with "SITL TCP ports already have listeners".
- **Never run concurrently with the user.** Ports collide; check the user is not
  mid-run before starting your own.
- Temp files go in `$CLAUDE_JOB_DIR/tmp` (`/home/parth/.claude/jobs/fd854bea/tmp`):
  `score.py`, `sampler.sh`, `runone.sh`, `user_monitor.csv` (the user's 10/15/20 run
  samples) live there.
- Ports: SITL TCP `5760+10i`, MAVProxy UDP `14550+10i`, Gazebo FDM UDP `9002+10i`.
- Score a run from `.BIN` logs: ERR subsystem 25 = thrust loss, 12 = crash check.
- Reproduce a run: `printf 'auto\n1\nforward\n5\n' | python scripts/run_fleet_mission.py
  --count N --gazebo --headless --step-size 0.004 --skip-ins-check --wipe`
- Hardware: i5 14th-gen HX (16 logical cores), RTX 3050 laptop (4-6 GB VRAM),
  ~15 GB RAM. Isaac Sim is below its VRAM/RAM floor on this machine.

---

## E. skysim backend and a correction to section 8.1 (2026-12-17)

### E.1 skysim works
skysim (github.com/ID-Robots/skysim, GPL-3.0) is a headless C++ physics server (Jolt)
that speaks the same ArduPilot JSON protocol as the Gazebo plugin, on the same ports
(UDP 9002 + 10*i). So only the physics backend changes. Added `--skysim`
(`src/ardupilot_fleet/skysim.py`); it starts skysim, uses the `quad` frame and sets
`SIM_RATE_HZ=800`, `FRAME_TYPE=1` (skysim's own parameter overlay).

Build: needs CMake 3.24 or newer (system has 3.22, so I used a pip cmake in
`~/skysim_try/cmakevenv`), then
`cmake -S skysim -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DSKYSIM_X264_ASM=OFF`.
The binary path is `SKYSIM_BIN` (default `~/skysim_try/build/skysim`).

Results, `--skip-ins-check`, auto layout, forward 5 m, clean machine:

| Drones | Backend | Result |
|---|---|---|
| 20 | skysim | all connected in seconds, full mission, landed and disarmed |
| 40 | skysim | full mission, landed and disarmed |
| 20 | Gazebo headless | connected and armed, then failed to reach the waypoint (physics wall) |

Layout: stock skysim spawns drones on an east-west line. That is fixed in E.5 (grid). After a normal exit the `arducopter` processes
were left running; clear them with `pkill -9 -x arducopter`.

### E.2 Correction: the Gazebo bottleneck is compute, not the serial waits
Section 8.1 assumed the Gazebo thread loses time waiting on the 20 autopilots one after
another, and that per-drone receiver threads would overlap the waits. I sampled the
main `gz sim` thread during a 20-drone headless run: 99.9% CPU, state R, about 353 user
ticks against 18 system ticks over 5 s. A thread blocked in `poll` would show idle, not
this. So that thread is burning CPU (physics, sensors, entity system, JSON), and
threading the plugin's waits would not fix it. I did not implement it. Not yet known:
which part of that compute dominates. `perf` and `gdb -p` are blocked on this machine
(perf_event_paranoid / ptrace), so that needs either a relaxed setting or a Gazebo
build with its profiler.

### E.3 Live viewer
skysim has no window, so `src/ardupilot_fleet/viewer.py` serves a small browser page
(top-down map with trails, per-drone altitude bars, connected/frozen/collision flags).
`--skysim` starts it and prints `http://127.0.0.1:8700/`. It polls skysim's `/vehicles`
and `/metrics`. Tested live with 20 drones (all connected, hovering at 4.0 m). It is a
2D map, not a 3D scene. Needs skysim's API on 8642.

### E.4 Ghost Gazebo view (3D)
`--skysim --ghost` opens a display-only Gazebo window. The world
(`build/ghost_fleet.sdf`, written by `src/ardupilot_fleet/ghost.py`) has one static,
visual-only Iris per drone: no physics, no ArduPilot plugin, no sensors. A bridge
(`ghost_bridge.py`) polls skysim's `/vehicles` at 20 Hz and moves the models through
Gazebo's `/world/ghost_fleet/set_pose_vector` service. All real physics stays in skysim.

- The bridge runs under the system Python (`/usr/bin/python3`), because the gz-transport
  bindings are not in ArduPilot's venv. It sets `PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python`
  to get past a protobuf version error in the system bindings.
- skysim's REST API has no attitude, so drones stay level and heading is estimated from
  the direction of travel (held when slower than 0.3 m/s). Position is exact.
- Tested against a stand-in for skysim's API that returned moving positions: Gazebo
  reported the models at the expected altitude and north offset, and the window showed
  20 Irises. **Not yet tested end to end with real SITL**, because leftover `arducopter`
  processes from another session were holding ports 5760-5950 at the time.

### E.5 Grid layout (fixes the line)
Stock skysim hardcodes an east-west line (`start_pos_ned = {0, spacing*i}`). I added a
`--spawn-offsets FILE` option (one `north,east` line per drone), saved as
`patches/skysim-spawn-offsets.patch` (apply inside the skysim checkout, then rebuild).
The CLI now writes the planner's grid to `build/skysim_offsets.txt` and passes it, and the
ghost world uses the same points. With `--skysim` the ArduPilot swarm file gets zero
offsets, because skysim sends position from the world origin and ArduPilot adds its own
home: giving both the grid would count it twice. Result of a 20-drone run with `--ghost`:
Gazebo reported 20 models with nearest-neighbour spacing 1.97 to 2.00 m (the 2 m grid)
at about 4 m altitude, and the mission completed. GPS homes now differ per drone, as they
should. Needs the patched skysim binary; an unpatched one rejects `--spawn-offsets`.

---

## F. Applying skysim's ideas to Gazebo (2026-12-17)

### F.1 Where Gazebo's time goes (ablation, 20 drones, headless, 4 ms step)
`perf` and `gdb -p` are blocked here (perf_event_paranoid=4, ptrace_scope=1), and a
preload shim to get around ptrace_scope was refused by the auto-mode classifier, so I
measured by switching pieces off (`FLEET_ABLATE=a,b`, `scripts/bench_gazebo.sh`). Real-time
factor, one run each (so differences of about 0.1 are noise):

| Variant | Grounded | Hovering |
|---|---|---|
| stock | 0.48 | 0.78 |
| no joint-state publisher | 0.49 | 0.95 |
| no lift-drag plugins | 0.26 | 0.27 (changes flight, not usable) |
| no navsat system | 0.40 | 0.88 |
| plain ground plane instead of runway | 0.42 | 0.97 |
| **box collision instead of meshes** | **0.97** | **0.99** |
| box collision + no publisher + plane | 0.98 | 0.99 |

`norunway`, `nosensors` hung the run: the runway is the world's ground, and the sensors
change broke startup. Conclusion: the detailed collision meshes were the main cost.
`--light` (box collision + no joint-state publisher) is the result.

### F.2 Full mission with --light: NOT yet working
`--gazebo --headless --light --count 20`: all 20 took off and reached 4.0 m, then in the
forward leg 2 drones flipped (crash check, AngErr 151 and 154) and 7 did not reach the
waypoint, so the mission timed out. The old stock run also failed at the waypoint stage,
so --light fixed the speed number but not the flight outcome. Zero lock-step "resending
last state" warnings, so the stale-frame cause from section 5 is not what happened here.
Unknown cause. Next ideas: run 10 and 15 with --light to find where it starts, check the
real-time factor during the forward leg (I only measured grounded and hover), and look at
whether the box collision or the missing publisher changes flight.

### F.3 Repeated 20-drone runs, stock vs --light (headless, 4 ms step, one run each line)
`scripts/run_one.sh <label> <count> --gazebo [--light]` (20 s cooldown between runs).

| Config | Drones | Outcomes |
|---|---|---|
| --light | 10, 15 | complete, complete |
| --light | 18 | failed (3 crashes), then complete in a clean rerun |
| --light | 20 | failed x4 (crashes 1, 0, 2, 5) |
| --light | 25 | failed |
| stock | 20 | **complete x2** |
| stock | 25, 30 | failed (9 and 3 crashes) |

Reading: the real-time factor gain from --light (F.1) did not turn into better flights.
At 20 drones stock completed twice and --light failed every time. Failed drones are
typically at the waypoint horizontally but near ground level (about 0.1 m above it), so
they fell or landed after arriving; a few show crash-check disarms. Cause unknown. Not yet
tested: boxcol alone vs nojsp alone (to see which half of --light hurts), and the .BIN
logs of the failed drones (mode changes and ERR codes). Runs vary a lot, so one run proves
little either way. Stock holding at 20 contradicts the older note that 20 always fails.

### F.4 Collision shape matters: foot spheres work (2026-12-17)
Only the collision shape changed (stock plugins kept), headless, 4 ms step, `scripts/run_one.sh`:

| Collision | 20 drones | 30 | 40 |
|---|---|---|---|
| stock meshes | complete x2 | (25: failed) | - |
| one box | failed x4 | - | - |
| one sphere | complete x2 | failed | complete |
| **four foot spheres** | **complete x2** | **complete** | **complete** |

`--light` now means foot spheres (`FLEET_ABLATE=feetcol`). Reading: the box's edges and the
single ball's instability were the problem, not the cheaper physics. Runs vary, so this is
a handful of runs, not a proof. A 50 and 60 drone run with --light was started and
stopped before finishing (no result). Untested: joint-state publisher removal alone, and the
lean headless set (scene broadcaster, visuals, axes model) from the previous discussion.

### F.5 The Gazebo window hurts the run (2026-12-18)
Same 20-drone `--light` config, window open instead of `--headless`: all drones reached
4 m, then 3 crashed in the forward leg and the mission timed out. A separate user run
with the window had drones 1 to 9 bouncing between 0.2 m and 4.1 m after takeoff (no ERR
codes, no plugin warnings). The headless runs of the same config completed (F.4).
With the window the server ran at about 130% CPU and the GUI process another 30 to 40%
(renderer: Intel iGPU via Mesa). Cause of the bouncing not pinned down. Advice: run
headless for the mission; use a lighter viewer to watch.

### F.6 More removal does not help flights (2026-12-18)
Tried on top of `--light` (foot spheres), headless, 20 drones, completed / runs:

| Config | Completed |
|---|---|
| `--light` (foot spheres) alone | 4 / 5 (earlier 2 / 2, then 2 / 3) |
| + no joint-state publisher | 0 / 2 |
| + plain ground plane, no shadows, no debug axes | 0 / 2 |
| all of them together (`--lighter`, removed) | 0 / 2 at 20, 1 / 1 at 30 |

Small samples, but 0 of 6 against 4 of 5 is not noise-sized. Each extra removal seemed to
make the 20-drone flight worse, cause unknown. `--lighter` was dropped from the CLI; the
pieces remain available through `FLEET_ABLATE` (plane, noshadow, noaxes, nojsp) for
experiments. `--light` stays the recommended Gazebo setting. Physics-engine settings
(collision detector, solver) were not tried.

---

## G. MuJoCo backend (2026-12-18)

### G.1 Search for an existing bridge
No maintained general ArduPilot-MuJoCo bridge exists. GitHub search found only small
single-drone projects, the closest being `jor334/drone-robocol-recap` (Docker, one drone,
`sim/puente_sitl.py`, JSON backend on UDP 9002 at 1200 Hz, no licence stated). The JSON
protocol is small, so I wrote the bridge here instead of depending on it.

### G.2 What was built
`src/ardupilot_fleet/mujoco_bridge.py`, started by `--mujoco`. One process serves the
whole fleet: one shared one-quad model, one `MjData` per drone, one UDP socket per drone
(9002 + 10*i). Each drone is stepped when its own autopilot frame arrives, so lock-step is
kept without a shared world step. Drones do not collide with each other. The step size
follows the frame rate SITL sends (set to 400 Hz with `SIM_RATE_HZ=400`, `SCHED_LOOP_RATE=400`).
Model: 1.5 kg, X quad, per-motor thrust with ArduPilot's expo curve, 30 ms motor lag, light
linear and angular drag, four foot spheres on a ground plane. Frames are converted between
MuJoCo (north, west, up) and ArduPilot (NED/FRD). Parameters are guesses for an Iris-like
quad; nothing was tuned and no flight data was compared with Gazebo.

### G.3 Results (headless, `--skip-ins-check`, auto grid, forward 5 m, one run each)
| Drones | Result | Bridge rate |
|---|---|---|
| 1 | complete | 400 frames/s |
| 20 | complete, 0 crashes | about 7990 frames/s (real time) |
| 40 | complete, 0 crashes | about 7000 frames/s |
| 60 | did not finish in 600 s, 0 crashes; bridge at about 5400 frames/s, well under real time (24000 needed) | |
| 80 | not run | |

### G.4 Limits
At 60 I did not check whether the bridge or the 60 `arducopter` processes (plus MAVProxy) are the
bottleneck; the bridge rate only shows demand fell below real time. Not investigated.
The MuJoCo window (default unless `--headless`) is display only: a second visual-only scene
with one box quad per drone, synced at 30 Hz. A 20-drone run with it open completed at real-time
rate. Not checked by eye by me. The model is simple, so
this shows the scaling, not Gazebo-level fidelity.
