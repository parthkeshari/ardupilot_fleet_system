#!/usr/bin/env bash
# Set up everything this repo needs on a fresh Ubuntu 22.04 PC.
# The reference is docs/01-getting-started.md; this script runs the same steps.
#
# Usage: scripts/setup_new_pc.sh [base] [mujoco] [skysim] [gazebo]   (default: all)
#
# Run it from a normal terminal: no conda env, no ROS sourced, no venv active.
# It needs sudo for apt. It takes a long time, so use tmux.
set -euo pipefail

ARDUPILOT_HOME="${ARDUPILOT_HOME:-$HOME/ardupilot_sitl}"
SKYSIM_DIR="${SKYSIM_DIR:-$HOME/skysim_try}"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENV="$ARDUPILOT_HOME/venv"

# Versions that were tested together.
ARDUPILOT_GAZEBO_COMMIT=ea112663005f03b47086b78fab5fb5b410ce87eb
SKYSIM_COMMIT=553660488dac85ee61bf55189ecaf5280a6290bf
MUJOCO_VERSION=3.11.0

steps=("$@"); [ ${#steps[@]} -eq 0 ] && steps=(base mujoco skysim gazebo)
want() { for s in "${steps[@]}"; do [ "$s" = "$1" ] && return 0; done; return 1; }

# Refuse to run in a polluted shell: these break the CMake builds and the venv.
if [ -n "${CONDA_PREFIX:-}" ] || [ -n "${VIRTUAL_ENV:-}" ] || [ -n "${ROS_DISTRO:-}" ]; then
  echo "Your shell has conda, a venv or ROS active. Open a fresh terminal and run again." >&2
  echo "  CONDA_PREFIX=${CONDA_PREFIX:-} VIRTUAL_ENV=${VIRTUAL_ENV:-} ROS_DISTRO=${ROS_DISTRO:-}" >&2
  exit 1
fi
if ! grep -q 'Ubuntu 22.04' /etc/os-release; then
  echo "Warning: only Ubuntu 22.04 has been tested." >&2
fi

base() {
  sudo apt-get update
  sudo apt-get install -y git curl wget build-essential python3 python3-venv python3-pip python3-tk tmux

  # ArduPilot
  if [ ! -d "$ARDUPILOT_HOME/.git" ]; then
    git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git "$ARDUPILOT_HOME"
  fi
  cd "$ARDUPILOT_HOME"
  git submodule update --init --recursive
  Tools/environment_install/install-prereqs-ubuntu.sh -y
  # shellcheck disable=SC1090
  . "$HOME/.profile" || true

  # The venv the fleet script expects (inside the ArduPilot folder).
  [ -d "$VENV" ] || python3 -m venv "$VENV"
  "$VENV/bin/pip" install --upgrade pip wheel
  "$VENV/bin/pip" install pymavlink MAVProxy pexpect "empy==3.3.4" future pyserial lxml numpy matplotlib

  # Required patch: unique temp file per drone (otherwise every drone starts as the last one).
  if git apply --check "$REPO_ROOT/patches/ardupilot-run-in-terminal-window.patch" 2>/dev/null; then
    git apply "$REPO_ROOT/patches/ardupilot-run-in-terminal-window.patch"
    echo "Applied the run_in_terminal_window.sh patch."
  elif grep -q 'mktemp' Tools/autotest/run_in_terminal_window.sh; then
    echo "run_in_terminal_window.sh patch already applied."
  else
    echo "ERROR: could not apply patches/ardupilot-run-in-terminal-window.patch." >&2
    echo "Edit Tools/autotest/run_in_terminal_window.sh by hand (see docs/01, Step 2)." >&2
    exit 1
  fi

  ./waf configure --board sitl
  ./waf copter
  test -x build/sitl/bin/arducopter && echo "SITL built."

  # Environment variables, once.
  if ! grep -q 'ARDUPILOT_HOME' "$HOME/.bashrc"; then
    {
      echo "export ARDUPILOT_HOME=$ARDUPILOT_HOME"
      echo "export SKYSIM_BIN=$SKYSIM_DIR/build/skysim"
      echo "alias fleet='source $VENV/bin/activate && cd $REPO_ROOT'"
    } >> "$HOME/.bashrc"
    echo "Added ARDUPILOT_HOME, SKYSIM_BIN and the 'fleet' alias to ~/.bashrc (open a new terminal)."
  fi
}

mujoco() {
  [ -x "$VENV/bin/pip" ] || { echo "Run the 'base' step first." >&2; exit 1; }
  "$VENV/bin/pip" install "mujoco==$MUJOCO_VERSION"
  "$VENV/bin/python" -c "import mujoco; print('mujoco', mujoco.__version__)"
}

skysim() {
  # skysim needs CMake >= 3.24 (Ubuntu 22.04 has 3.22): keep a newer one in its own venv.
  sudo apt-get install -y git build-essential ninja-build nasm python3-venv
  mkdir -p "$SKYSIM_DIR"
  cd "$SKYSIM_DIR"
  [ -d cmakevenv ] || python3 -m venv cmakevenv
  cmakevenv/bin/pip install cmake ninja
  [ -d skysim/.git ] || git clone https://github.com/ID-Robots/skysim.git skysim
  cd skysim
  git checkout "$SKYSIM_COMMIT"
  if git apply --check "$REPO_ROOT/patches/skysim-spawn-offsets.patch" 2>/dev/null; then
    git apply "$REPO_ROOT/patches/skysim-spawn-offsets.patch"
  elif grep -q 'spawn_offsets' src/main.cpp; then
    echo "skysim spawn-offsets patch already applied."
  else
    echo "ERROR: skysim spawn-offsets patch does not apply." >&2; exit 1
  fi
  cd "$SKYSIM_DIR"
  "$SKYSIM_DIR/cmakevenv/bin/cmake" -S skysim -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
  "$SKYSIM_DIR/cmakevenv/bin/cmake" --build build -j"$(nproc)"
  test -x build/skysim && echo "skysim built at $SKYSIM_DIR/build/skysim"
}

gazebo() {
  sudo apt-get install -y curl lsb-release gnupg
  sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
    -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
  sudo apt-get update
  # No GStreamer dev packages on purpose: they often fail to install and only the unused camera plugin needs them.
  sudo apt-get install -y gz-harmonic libgz-sim8-dev rapidjson-dev libopencv-dev cmake

  [ -d "$ARDUPILOT_HOME" ] || { echo "Run the 'base' step first (ARDUPILOT_HOME=$ARDUPILOT_HOME)." >&2; exit 1; }
  local dir="$ARDUPILOT_HOME/gz_ws/src"
  mkdir -p "$dir"
  cd "$dir"
  [ -d ardupilot_gazebo/.git ] || git clone https://github.com/ArduPilot/ardupilot_gazebo.git
  cd ardupilot_gazebo
  git checkout "$ARDUPILOT_GAZEBO_COMMIT"
  # Make the GStreamer check optional and build only the plugin the fleet needs.
  sed -i 's/^pkg_check_modules(GST REQUIRED /pkg_check_modules(GST /' CMakeLists.txt
  rm -rf build
  export GZ_VERSION=harmonic
  # System cmake on purpose (pip CMake 4.x breaks the jsoncpp config).
  /usr/bin/cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
  /usr/bin/cmake --build build --target ArduPilotPlugin -j"$(nproc)"
  test -f build/libArduPilotPlugin.so && echo "Gazebo plugin built."
}

want base && base
want mujoco && mujoco
want skysim && skysim
want gazebo && gazebo
echo
echo "Done. Open a NEW terminal, then:  fleet && python scripts/run_fleet_mission.py --count 3"
