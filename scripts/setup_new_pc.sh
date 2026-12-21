#!/usr/bin/env bash
# Rebuild the external pieces this repo needs on a fresh Ubuntu 22.04 PC.
# Usage: scripts/setup_new_pc.sh [base] [gazebo] [mujoco] [skysim]   (default: all)
# Versions match the original machine (see the pinned commits below).
set -euo pipefail

ARDUPILOT_HOME="${ARDUPILOT_HOME:-$HOME/ardupilot_sitl}"
SKYSIM_DIR="${SKYSIM_DIR:-$HOME/skysim_try}"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

ARDUPILOT_COMMIT=5813fd62841fc74a43fef813bac19f6ce5cdd42c
ARDUPILOT_GAZEBO_COMMIT=ea112663005f03b47086b78fab5fb5b410ce87eb
SKYSIM_COMMIT=553660488dac85ee61bf55189ecaf5280a6290bf

steps=("$@"); [ ${#steps[@]} -eq 0 ] && steps=(base gazebo mujoco skysim)
want() { for s in "${steps[@]}"; do [ "$s" = "$1" ] && return 0; done; return 1; }

base() {
  # ArduPilot SITL + venv with pymavlink/MAVProxy
  sudo apt-get update
  sudo apt-get install -y git python3-venv python3-pip build-essential
  if [ ! -d "$ARDUPILOT_HOME/.git" ]; then
    git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git "$ARDUPILOT_HOME"
  fi
  cd "$ARDUPILOT_HOME"
  git checkout "$ARDUPILOT_COMMIT"
  git submodule update --init --recursive
  Tools/environment_install/install-prereqs-ubuntu.sh -y
  [ -d venv ] || python3 -m venv venv
  venv/bin/pip install --upgrade pip
  venv/bin/pip install pymavlink MAVProxy empy==3.3.4 future
  ./waf configure --board sitl
  ./waf copter
  echo "NOTE: the original PC had a small local edit to Tools/autotest/run_in_terminal_window.sh"
  echo "      (mktemp instead of a date-based temp name). Not needed unless you hit temp-file clashes."
}

gazebo() {
  # Gazebo Harmonic + ardupilot_gazebo plugin
  sudo apt-get install -y curl lsb-release gnupg
  sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
    -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
  sudo apt-get update
  sudo apt-get install -y gz-harmonic libgz-sim8-dev rapidjson-dev \
    libopencv-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl cmake
  local dir="$ARDUPILOT_HOME/gz_ws/src"
  mkdir -p "$dir"
  [ -d "$dir/ardupilot_gazebo/.git" ] || git clone https://github.com/ArduPilot/ardupilot_gazebo.git "$dir/ardupilot_gazebo"
  cd "$dir/ardupilot_gazebo"
  git checkout "$ARDUPILOT_GAZEBO_COMMIT"
  export GZ_VERSION=harmonic
  cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
  cmake --build build -j"$(nproc)"
  test -f build/libArduPilotPlugin.so && echo "Gazebo plugin built."
}

mujoco() {
  # Install into the Python you run the fleet script with.
  python3 -m pip install --user mujoco numpy
  python3 -c "import mujoco; print('mujoco', mujoco.__version__)"
}

skysim() {
  # skysim needs CMake >= 3.24 (Ubuntu 22.04 ships 3.22), so use pip's cmake.
  sudo apt-get install -y git build-essential ninja-build nasm python3-venv
  mkdir -p "$SKYSIM_DIR"
  cd "$SKYSIM_DIR"
  [ -d cmakevenv ] || python3 -m venv cmakevenv
  cmakevenv/bin/pip install cmake ninja
  [ -d skysim/.git ] || git clone https://github.com/ID-Robots/skysim.git skysim
  cd skysim
  git checkout "$SKYSIM_COMMIT"
  # Spawn-grid patch used by --skysim (skip if already applied).
  if git apply --check "$REPO_ROOT/patches/skysim-spawn-offsets.patch" 2>/dev/null; then
    git apply "$REPO_ROOT/patches/skysim-spawn-offsets.patch"
  else
    echo "Patch already applied or does not apply cleanly; check manually if --spawn-offsets is missing."
  fi
  PATH="$SKYSIM_DIR/cmakevenv/bin:$PATH"
  cmake -B ../build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
  cmake --build ../build -j"$(nproc)"
  test -x ../build/skysim && echo "skysim built at $SKYSIM_DIR/build/skysim"
}

want base && base
want gazebo && gazebo
want mujoco && mujoco
want skysim && skysim
echo "Done. Test with: python scripts/run_fleet_mission.py --count 3"
