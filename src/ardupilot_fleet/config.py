"""Paths and constants shared across the fleet package."""

import os
from pathlib import Path

# src/ardupilot_fleet/config.py -> workspace root
PROJECT_ROOT = Path(__file__).resolve().parents[2]
BUILD_DIR = PROJECT_ROOT / 'build'
ARDUPILOT_ROOT = Path(os.environ.get(
    'ARDUPILOT_HOME', Path.home() / 'ardupilot_sitl')).expanduser().resolve()
SIM_VEHICLE = ARDUPILOT_ROOT / 'Tools' / 'autotest' / 'sim_vehicle.py'
DEFAULT_PORT = 5760
MAVPROXY_PORT = 14550
MAX_DRONES = 255  # MAVLink system IDs available to ArduPilot: 1 through 255.
MAVPROXY = ARDUPILOT_ROOT / 'venv' / 'bin' / 'mavproxy.py'
GAZEBO_PLUGIN = ARDUPILOT_ROOT / 'gz_ws' / 'src' / 'ardupilot_gazebo'
GAZEBO_MODEL_DIR = BUILD_DIR / 'gazebo_models'
GAZEBO_WORLD_PATH = BUILD_DIR / 'generated_iris_fleet.sdf'
SWARM_PATH = BUILD_DIR / 'generated_swarminit.txt'
RUN_DIR = BUILD_DIR / 'run_data'
