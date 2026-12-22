# Getting started

This guide takes a **brand-new Ubuntu 22.04 PC** to a working fleet run. It assumes
nothing is installed. It is built from setting up a second PC from scratch, and the
"If it fails" table lists the errors that actually came up. The ArduPilot, venv,
patch and Gazebo-plugin steps were confirmed on that PC; the skysim and MuJoCo
steps follow the original machine's setup.

Prefer a script? `scripts/setup_new_pc.sh` runs the same steps (see the end of this
page). Reading the steps once first is still worth it, because you will need them if
a step fails.

## What you are installing

This repo is only the orchestration layer. It drives four other things, which you
install yourself:

| Piece | Needed for | Where it goes |
|-------|-----------|---------------|
| ArduPilot SITL (built), its Python venv | **everything** | `~/ardupilot_sitl` |
| Gazebo Harmonic + `ardupilot_gazebo` plugin | `--gazebo` | plugin in `~/ardupilot_sitl/gz_ws/src/` |
| MuJoCo (Python package) | `--mujoco` | the venv |
| skysim (built from source) | `--skysim` | `~/skysim_try/` |

You only need to install the physics backends you plan to use. Do **Steps 1-4** first
and test with a plain run before adding any of them.

## Rules that avoid most of the trouble

These come from the problems actually hit on a second PC.

1. **Use one terminal and one Python environment.** Run the fleet script from the
   ArduPilot venv (`source ~/ardupilot_sitl/venv/bin/activate`). If your prompt shows
   `(base)`, run `conda deactivate` first. Do not mix in conda, ROS, or the system
   Python.
2. **Do not `source /opt/ros/.../setup.bash`** in the terminal you build or run in.
3. **Set the environment variables (Step 4) in `~/.bashrc`.** A fresh terminal has none
   of your `export` lines, and the script then looks in the wrong place.
4. **Run the mission at the PC's own screen**, not over SSH. The waypoint map, the
   live plot, MuJoCo and Gazebo all open windows. (SSH is fine for builds and
   `--headless` runs.)
5. **Build the Gazebo plugin with the system `cmake`**, not the pip one. Build skysim
   with the pip one. They need different versions (see Steps 6 and 7).

## Step 1 - system packages and this repo

```bash
sudo apt update
sudo apt install -y git curl wget build-essential python3 python3-venv python3-pip python3-tk tmux
git clone https://github.com/parthkeshari/ardupilot_fleet_system.git ~/ardupilot_fleet_ws
```

`python3-tk` is what lets the waypoint map and the live plot open. `tmux` is for the long
builds: run `tmux new -s setup` first so a dropped connection does not kill them
(`tmux attach -t setup` to come back).

Check the OS: `lsb_release -d` should say Ubuntu 22.04. Other versions are untested.
You need roughly 20 GB of free disk for ArduPilot, Gazebo and skysim.

## Step 2 - ArduPilot SITL

```bash
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git ~/ardupilot_sitl
cd ~/ardupilot_sitl
git submodule update --init --recursive
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
```

The prerequisites script can ask you to log out and back in (it adds you to the
`dialout` group). Do that if it says so, then reopen the terminal.

### The Python venv

The fleet script expects a venv **inside** the ArduPilot folder:

```bash
python3 -m venv ~/ardupilot_sitl/venv
~/ardupilot_sitl/venv/bin/pip install --upgrade pip wheel
~/ardupilot_sitl/venv/bin/pip install pymavlink MAVProxy pexpect "empy==3.3.4" future pyserial lxml numpy matplotlib
```

- `pexpect` is easy to miss and `sim_vehicle.py` crashes without it
  (`ModuleNotFoundError: No module named 'pexpect'`).
- `numpy` and `matplotlib` are for the live plot and the saved plots.
- Create the venv **without** `--system-site-packages`. Mixing in the apt matplotlib
  breaks plotting.

### The one ArduPilot patch you must apply

ArduPilot starts each drone through `run_in_terminal_window.sh`, which names its temp
file by the **second**. All drones launch within the same second, so they overwrite one
another and every drone starts as the last one. The symptoms are all drones reporting
`MAV_SYSID=3`, `bind failed on port 5780 - Address already in use`, and
`TimeoutError: SITL TCP MAVLink port did not open for drone(s): 1, 2`.

Apply the fix (it swaps the date-based name for `mktemp`):

```bash
cd ~/ardupilot_sitl
git apply ~/ardupilot_fleet_ws/patches/ardupilot-run-in-terminal-window.patch
git diff --stat      # must show Tools/autotest/run_in_terminal_window.sh, 1 file
```

If `git apply` says it does not apply, make the same edit by hand: in
`Tools/autotest/run_in_terminal_window.sh`, delete the two lines that set `FILENAME=` and
`FILEPATH=` and put this one in their place:

```bash
  FILEPATH=$(mktemp "${TMPDIR%/}/ritw-XXXXXXXX")
```

Later `git pull`s inside `~/ardupilot_sitl` will complain about this change. Run
`git stash`, pull, then `git stash pop`.

### Build SITL

```bash
cd ~/ardupilot_sitl
./waf configure --board sitl
./waf copter
ls build/sitl/bin/arducopter      # must exist
```

The first build takes 5-15 minutes. If the binary is missing the run stops with
`Vehicle binary (...arducopter) does not exist`.

## Step 3 - Python packages for the fleet script

Already done by the venv step above. Check it with:

```bash
source ~/ardupilot_sitl/venv/bin/activate
python -c "import pymavlink, pexpect, numpy, matplotlib, tkinter; print('python deps ok')"
```

## Step 4 - environment variables

```bash
cat >> ~/.bashrc <<'EOF'
export ARDUPILOT_HOME=$HOME/ardupilot_sitl
export SKYSIM_BIN=$HOME/skysim_try/build/skysim
alias fleet='source $HOME/ardupilot_sitl/venv/bin/activate && cd $HOME/ardupilot_fleet_ws'
EOF
source ~/.bashrc
echo "$ARDUPILOT_HOME"      # must print the path, not an empty line
```

If you installed ArduPilot somewhere else, put that path in `ARDUPILOT_HOME`. After this,
typing `fleet` in any new terminal activates the venv and moves into the repo.

## Step 5 - first run (no 3D world)

This checks SITL, MAVProxy and the scripts without any physics backend:

```bash
fleet
python scripts/run_fleet_mission.py --count 3
```

You will be asked:
1. `Spawn layout [auto/manual]` - type `auto`.
2. `Waypoint entry [map/type]` - press Enter for the **map**, then click waypoints
   (left-click adds, right-click or Backspace undoes, Enter finishes). Type `type` for
   the old forward/back/left/right prompts.

A good run prints `armed`, `All drones reached 4.0 m`, `Waypoint reached`, and
`Mission complete; all vehicles landed and disarmed.` A live plot window opens while it
flies, and `build/trajectories/<time>/` gets CSVs and plots when it ends.

Harmless messages you can ignore: `Failed to download /SRTM3/filelist_python ...`
(MAVProxy terrain download).

Do this check before installing anything else. If it fails, fix it here.

## Step 6 - MuJoCo (optional)

```bash
fleet
pip install "mujoco==3.11.0"
python scripts/run_fleet_mission.py --count 3 --mujoco --skip-ins-check --wipe
```

3.11.0 is the version this was developed with. Add `--headless` to skip the MuJoCo
window. If a newer MuJoCo behaves oddly, pin 3.11.0.

## Step 7 - skysim (optional)

skysim needs **CMake 3.24 or newer**; Ubuntu 22.04 ships 3.22. Install a newer CMake in
its own venv so it does not interfere with anything else:

```bash
sudo apt install -y ninja-build nasm
mkdir -p ~/skysim_try && cd ~/skysim_try
python3 -m venv cmakevenv
./cmakevenv/bin/pip install cmake ninja
git clone https://github.com/ID-Robots/skysim.git skysim
cd skysim
git checkout 553660488dac85ee61bf55189ecaf5280a6290bf
git apply --check ~/ardupilot_fleet_ws/patches/skysim-spawn-offsets.patch \
  && git apply ~/ardupilot_fleet_ws/patches/skysim-spawn-offsets.patch
cd ~/skysim_try
./cmakevenv/bin/cmake -S skysim -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
./cmakevenv/bin/cmake --build build -j"$(nproc)"
ls build/skysim        # must exist
```

- The patch (`patches/skysim-spawn-offsets.patch`) adds the spawn-grid option the fleet
  script needs. It was written for the commit above; a newer skysim may not accept it.
  If `git apply --check` fails, stay on that commit.
- Run it:
  ```bash
  fleet
  python scripts/run_fleet_mission.py --count 3 --skysim --skip-ins-check --wipe
  ```
  It prints a `Live viewer: http://...` URL. Open it in a browser. Add `--ghost` for a
  display-only Gazebo window (needs Step 8).
- `SKYSIM_BIN` (Step 4) points the script at `~/skysim_try/build/skysim`. Change it if you
  built somewhere else.

## Step 8 - Gazebo Harmonic and the plugin (optional)

### 8a. Install Gazebo Harmonic

```bash
sudo apt install -y curl lsb-release gnupg
sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
  -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update
sudo apt install -y gz-harmonic libgz-sim8-dev rapidjson-dev libopencv-dev cmake
gz sim --version | head -1      # Gazebo Sim, version 8.x
```

### 8b. Build the ArduPilot plugin

Open a **new terminal** with no `(venv)` or `(base)` in the prompt and no ROS sourced.
Check `echo "$ARDUPILOT_HOME"` prints a path first.

```bash
mkdir -p "$ARDUPILOT_HOME/gz_ws/src" && cd "$ARDUPILOT_HOME/gz_ws/src" \
  && git clone https://github.com/ArduPilot/ardupilot_gazebo.git \
  && cd ardupilot_gazebo \
  && git checkout ea112663005f03b47086b78fab5fb5b410ce87eb

# The camera plugin needs GStreamer dev packages that often will not install
# (libgstreamer1.0-dev -> libunwind-dev "unmet dependencies"). The fleet does not use
# it, so make that check optional and build only the plugin we need.
sed -i 's/^pkg_check_modules(GST REQUIRED /pkg_check_modules(GST /' CMakeLists.txt

export GZ_VERSION=harmonic
/usr/bin/cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
/usr/bin/cmake --build build --target ArduPilotPlugin -j"$(nproc)"
ls -lh build/libArduPilotPlugin.so      # must exist
```

Why these specifics:
- `/usr/bin/cmake` on purpose: a pip-installed CMake 4.x (for example from the skysim
  venv) fails with `Compatibility with CMake < 3.5 has been removed`.
- `--target ArduPilotPlugin` because the camera plugin cannot compile without GStreamer.
- The `cd` is chained with `&&` so that an empty `ARDUPILOT_HOME` stops the command
  instead of cloning into the wrong folder (an earlier attempt created
  `/gz_ws` and cloned inside the skysim folder).

### 8c. Run

```bash
fleet
python scripts/run_fleet_mission.py --count 3 --gazebo --step-size 0.004 --skip-ins-check --wipe
```

The script sets `GZ_SIM_SYSTEM_PLUGIN_PATH` and the model paths for you. If it says
`Gazebo plugin is not built yet`, the `.so` from 8b is missing.

## Quick checks

```bash
ls ~/ardupilot_sitl/build/sitl/bin/arducopter                          # SITL built
ls ~/ardupilot_sitl/venv/bin/mavproxy.py                               # venv has MAVProxy
cd ~/ardupilot_sitl && git diff --stat                                 # RiTW patch applied
ls ~/ardupilot_sitl/gz_ws/src/ardupilot_gazebo/build/libArduPilotPlugin.so   # Gazebo (optional)
ls ~/skysim_try/build/skysim                                           # skysim (optional)
~/ardupilot_sitl/venv/bin/python -c "import mujoco; print(mujoco.__version__)"   # MuJoCo (optional)
```

## The flags

| Flag | What it does |
|------|--------------|
| `--count N` | Fleet size. Prompts if you leave it off. |
| `--gazebo` | Show the fleet in Gazebo Harmonic (otherwise ArduPilot's built-in physics). |
| `--headless` | Run Gazebo (or the MuJoCo bridge) with no GUI window. Much lighter; good for big fleets or servers. |
| `--light` | Gazebo only: four small foot spheres instead of the detailed collision meshes. About doubles the real-time factor at 20 drones. |
| `--skysim` | Use the skysim physics server instead of Gazebo. See [docs/06](06-other-physics-backends.md). |
| `--ghost` | With `--skysim`: open a display-only Gazebo window that mirrors the fleet. |
| `--mujoco` | Use the built-in MuJoCo bridge. Opens a MuJoCo window unless `--headless`. |
| `--no-live-plot` | Do not open the live XY / altitude / roll / pitch / yaw / throttle window. The files are still saved. |
| `--step-size S` | Gazebo physics step in seconds (default 0.001). `0.004` is the usual choice for bigger fleets - see [docs/03](03-scaling-and-performance.md). |
| `--skip-ins-check` | Skip ArduPilot's accel-consistency arming check. Useful because a lagging sim keeps resetting that check. Simulation only. |
| `--wipe` | Wipe the SITL virtual EEPROM on launch (clean parameters). |
| `--no-lockstep` | Don't make Gazebo wait for each autopilot every physics step. Faster but timing is less deterministic (didn't help the scaling problem - see docs/04). |
| `--speedup N` | SITL speedup passed through to `sim_vehicle.py`. |
| `--loop-rate {50,100,200,250,300,400}` | Force `SCHED_LOOP_RATE`. Normally picked automatically from `--step-size`. |

## What a run produces

- **Waypoint map** at the start (tap/click to place waypoints).
- **Live plot** during the flight: XY path, altitude, and roll / pitch / yaw / throttle with
  actual (solid) vs desired (dashed).
- **`build/trajectories/<time>/`** afterwards: CSVs per drone and `trajectory_xy.png`,
  `altitude.png`, `roll.png`, `pitch.png`, `yaw.png`, `throttle.png`. Redraw any old run with
  `python -m ardupilot_fleet.trajectory build/trajectories/<time>`.

## If it fails

| What you see | Why, and the fix |
|--------------|------------------|
| `ArduPilot source not found at /home/<you>/ardupilot_sitl; set ARDUPILOT_HOME` | `ARDUPILOT_HOME` is not set in this terminal (it appears after the prompts). Do Step 4 and open a new terminal. |
| `ModuleNotFoundError: No module named 'pexpect'` | The venv is missing a package. `~/ardupilot_sitl/venv/bin/pip install pexpect` (Step 2 lists all of them). Then clear leftovers (below). |
| `Vehicle binary (.../arducopter) does not exist` | SITL is not built. `cd ~/ardupilot_sitl && ./waf configure --board sitl && ./waf copter`. |
| `SITL TCP MAVLink port did not open for drone(s): 1, 2`, with every drone showing `MAV_SYSID=3` and `bind failed on port 5780` | The `run_in_terminal_window.sh` patch is missing. Apply it (Step 2). |
| The script hangs after SITL fails to start | It only waits for the ports. Press Ctrl+C, fix the cause, run again. |
| `SITL TCP ports already have listeners` / ports in use | Leftovers from an earlier run: `pkill -f arducopter; pkill -f mavproxy; pkill -f mujoco_bridge; pkill -f build/skysim; pkill -f 'gz sim'` |
| Terminal flooded with `No JSON sensor message received` and Ctrl+C does nothing | `--mujoco`/`--skysim` run ended but the `arducopter` processes survived. Open a second terminal and run the `pkill` line above. |
| `Gazebo plugin is not built yet` | Do Step 8b; check the `.so` exists. |
| `mkdir: cannot create directory '/gz_ws': Permission denied` | `ARDUPILOT_HOME` was empty, so the plugin went to the wrong place. Fix Step 4, delete any stray `ardupilot_gazebo` clone, redo 8b. |
| CMake: `Compatibility with CMake < 3.5 has been removed` | A pip CMake 4.x is first in your PATH (skysim venv, or an active venv). Build the plugin in a clean terminal with `/usr/bin/cmake`. |
| CMake: `Could not find ... RapidJSON` | `sudo apt install -y rapidjson-dev` (the first `apt` command can abort as a whole when one package in it is broken, so this gets skipped silently). |
| CMake: `No package 'gstreamer-1.0' found` / apt: `libgstreamer1.0-dev : Depends: libunwind-dev` | Use the `sed` and `--target ArduPilotPlugin` lines in 8b. Do not force-install GStreamer. |
| skysim: `CMake 3.24 or higher is required` | Use `~/skysim_try/cmakevenv/bin/cmake`, not the system one (Step 7). |
| Plots missing, or `3D`/matplotlib import errors | Install into the venv: `pip install numpy matplotlib`. Do not use the apt `python3-matplotlib`. |
| No waypoint map window, falls back to typing | No display or no tkinter: `sudo apt install -y python3-tk`, and run at the PC's screen. |
| `Live plot skipped: no display` | You are on SSH without a display. The CSVs and PNGs are still saved. |
| `Failed to download /SRTM3/filelist_python` | Harmless MAVProxy terrain download message. Ignore it. |

## Other things that will bite you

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

## The setup script

`scripts/setup_new_pc.sh` does Steps 1-8 for you:

```bash
cd ~/ardupilot_fleet_ws
chmod +x scripts/setup_new_pc.sh
scripts/setup_new_pc.sh              # everything
scripts/setup_new_pc.sh base mujoco  # or pick: base gazebo mujoco skysim
```

It needs `sudo` for apt and takes a long time (use `tmux`). If a step fails, run the
matching commands above by hand to see the real error. It has not been run on a clean
machine, so treat the step-by-step version above as the reference.

<!-- TODO: screenshot of a clean first run in Gazebo -->
