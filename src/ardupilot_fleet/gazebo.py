"""Gazebo world generation and launch."""

import os
import re
import subprocess
import time

from .config import (
    GAZEBO_MODEL_DIR, GAZEBO_PLUGIN, GAZEBO_WORLD_PATH, PROJECT_ROOT)

# How many 10 ms receive timeouts the ArduPilot plugin tolerates before it
# resends the last physics state to a vehicle. The stock model ships with 5
# (~50 ms), which is far too short for a large fleet: on a CPU-oversubscribed
# host the single Gazebo physics thread cannot service every SITL instance
# inside that window, so slower-scheduled vehicles get a *stale frame resent*
# mid-flight. That duplicated sensor sample jitters the EKF/rate loop, which
# shows up as a body-rate oscillation, "Potential Thrust Loss", and -- for the
# unluckiest vehicles -- a crash-check disarm. A generous value makes lock-step
# simply wait for the starved instance (the sim is already slower than real
# time) instead of corrupting its sensor stream.
LOCKSTEP_TIMEOUT_COUNT = 1000


def create_gazebo_world(points, step_size=None, lock_step=True):
    """Create a runway world with a port-isolated Iris model per vehicle."""
    source_model = GAZEBO_PLUGIN / 'models' / 'iris_with_ardupilot' / 'model.sdf'
    GAZEBO_MODEL_DIR.mkdir(parents=True, exist_ok=True)
    includes = []
    for index, (north, east, altitude, heading) in enumerate(points):
        # Every vehicle gets a private model copy so its plugin settings
        # (SITL port, lock-step, and the lock-step timeout) can be tuned
        # independently without mutating the shared stock model.
        model_name = f'ardupilot_iris_{index + 1}'
        model_dir = GAZEBO_MODEL_DIR / model_name
        model_dir.mkdir(parents=True, exist_ok=True)
        model_text = source_model.read_text(encoding='utf-8')
        model_text = model_text.replace(
            '<model name="iris_with_ardupilot">',
            f'<model name="{model_name}">', 1)
        model_text, replacements = re.subn(
            r'<fdm_port_in>\s*9002\s*</fdm_port_in>',
            f'<fdm_port_in>{9002 + 10 * index}</fdm_port_in>',
            model_text, count=1)
        if replacements != 1:
            raise RuntimeError(f'Could not assign Gazebo port for drone {index + 1}.')
        model_text, replacements = re.subn(
            r'<connectionTimeoutMaxCount>\s*\d+\s*</connectionTimeoutMaxCount>',
            f'<connectionTimeoutMaxCount>{LOCKSTEP_TIMEOUT_COUNT}'
            '</connectionTimeoutMaxCount>',
            model_text, count=1)
        if replacements != 1:
            raise RuntimeError(
                f'Could not set the lock-step timeout for drone {index + 1}.')
        if not lock_step:
            model_text, replacements = re.subn(
                r'<lock_step>\s*1\s*</lock_step>', '<lock_step>0</lock_step>',
                model_text, count=1)
            if replacements != 1:
                raise RuntimeError('Could not disable lock-step in the Iris model.')
        (model_dir / 'model.sdf').write_text(model_text, encoding='utf-8')
        (model_dir / 'model.config').write_text(
            '<?xml version="1.0"?>\n<model>\n'
            f'  <name>ArduPilot Iris {index + 1}</name>\n'
            '  <version>1.0</version>\n'
            '  <sdf version="1.9">model.sdf</sdf>\n'
            '  <description>ArduPilot Iris with an isolated SITL port.</description>\n'
            '</model>\n', encoding='utf-8')
        pose_yaw = 90.0 - heading
        pose = (
            f'<include>\n      <uri>model://{model_name}</uri>\n'
            f'      <name>uav_{index + 1}</name>\n'
            f'      <pose degrees="true">{east:.3f} {north:.3f} '
            f'{0.195 + altitude:.3f} 0 0 {pose_yaw:.3f}</pose>\n'
            '    </include>')
        includes.append(pose)

    base_world = (GAZEBO_PLUGIN / 'worlds' / 'iris_runway.sdf').read_text(encoding='utf-8')
    iris_include = re.compile(
        r'    <include>\s*<uri>model://iris_with_gimbal</uri>.*?</include>',
        re.DOTALL)
    if step_size is not None:
        base_world = re.sub(
            r'<max_step_size>[^<]*</max_step_size>',
            f'<max_step_size>{step_size}</max_step_size>', base_world, count=1)
    world, replacements = iris_include.subn('\n'.join(includes), base_world, count=1)
    if replacements != 1:
        raise RuntimeError('Could not find the stock Iris include in iris_runway.sdf.')
    world_path = GAZEBO_WORLD_PATH
    world_path.write_text(world, encoding='utf-8')
    return world_path


def launch_gazebo(world, headless=False):
    """Start the generated Iris runway world in Gazebo Harmonic."""
    env = os.environ.copy()
    plugin_build = str(GAZEBO_PLUGIN / 'build')
    resource_paths = [str(GAZEBO_MODEL_DIR), str(GAZEBO_PLUGIN / 'models'),
                      str(GAZEBO_PLUGIN / 'worlds')]
    if env.get('GZ_SIM_SYSTEM_PLUGIN_PATH'):
        plugin_build += os.pathsep + env['GZ_SIM_SYSTEM_PLUGIN_PATH']
    if env.get('GZ_SIM_RESOURCE_PATH'):
        resource_paths.append(env['GZ_SIM_RESOURCE_PATH'])
    env['GZ_VERSION'] = 'harmonic'
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = plugin_build
    env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(resource_paths)
    if not (GAZEBO_PLUGIN / 'build' / 'libArduPilotPlugin.so').is_file():
        raise RuntimeError('Gazebo plugin is not built yet; build it before using --gazebo.')
    print('Starting Gazebo Harmonic with the generated multi-Iris runway world.')
    process = subprocess.Popen(
        ['gz', 'sim', '-v4', '-r'] + (['-s', '--headless-rendering'] if headless else []) + [str(world)], cwd=PROJECT_ROOT, env=env,
        start_new_session=True)
    time.sleep(5)
    if process.poll() is not None:
        raise RuntimeError('Gazebo exited while starting; check its terminal output.')
    return process
