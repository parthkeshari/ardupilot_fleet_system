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


# What --light switches on: four small foot spheres instead of the detailed
# collision meshes. Measured (report.md section F): the mesh collision was the
# main cost, and foot spheres completed the mission at 20, 30 and 40 drones
# where a single box failed every time. Other removals are available through
# FLEET_ABLATE for experiments but are not part of --light.
LIGHT_ABLATIONS = {'feetcol'}
# Tried and rejected (report.md F.6): ground plane, no shadows, no axes, no
# joint-state publisher. Still available for experiments via FLEET_ABLATE.


def _ablations(light=False):
    """Cost-cutting switches: --light, plus FLEET_ABLATE=a,b experiments."""
    chosen = {item for item in os.environ.get('FLEET_ABLATE', '').split(',') if item}
    return chosen | (LIGHT_ABLATIONS if light else set())


def _drop_plugins(text, filename):
    """Remove every <plugin filename="..."> ... </plugin> block of one kind."""
    return re.sub(
        r'<plugin\s+filename="%s".*?</plugin>\s*' % re.escape(filename), '',
        text, flags=re.DOTALL)


GROUND_MODEL = """<model name="plain_ground">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry>
          <material><ambient>0.4 0.5 0.4 1</ambient><diffuse>0.4 0.5 0.4 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def write_light_iris(shape='box'):
    """Copy of the stock Iris body with cheap collision shapes.

    The stock model uses a mesh for the body and one shape per leg and rotor.
    The drone only touches the ground at takeoff and landing, so a primitive
    that reaches the same ground height (the model sits 0.195 m up at rest)
    is enough. shape: 'box' (one box), 'sphere' (one ball, can roll over when
    parked), or 'feet' (four small spheres where the legs end).
    Returns the model directory name.
    """
    import copy
    import xml.etree.ElementTree as ET
    source = GAZEBO_PLUGIN / 'models' / 'iris_with_standoffs'
    name = f'light_iris_{shape}'
    target = GAZEBO_MODEL_DIR / name
    tree = ET.parse(source / 'model.sdf')
    model = tree.getroot().find('model')
    surface = None
    for link in model.findall('link'):
        for collision in link.findall('collision'):
            if link.get('name') == 'base_link' and collision.get('name') == 'base_collision':
                surface = copy.deepcopy(collision.find('surface'))
            link.remove(collision)
    base = next(l for l in model.findall('link') if l.get('name') == 'base_link')
    if shape == 'box':
        shapes = [('base_collision', '0 0 -0.095 0 0 0', '<box><size>0.34 0.34 0.2</size></box>')]
    elif shape == 'sphere':
        shapes = [('base_collision', '0 0 0 0 0 0', '<sphere><radius>0.195</radius></sphere>')]
    elif shape == 'feet':
        shapes = [(f'foot_{i}', f'{x} {y} -0.185 0 0 0', '<sphere><radius>0.01</radius></sphere>')
                  for i, (x, y) in enumerate(
                      [(0.123, 0.22), (0.123, -0.22), (-0.123, 0.22), (-0.123, -0.22)])]
    else:
        raise ValueError(shape)
    for cname, pose, geometry in shapes:
        collision = ET.SubElement(base, 'collision', name=cname)
        ET.SubElement(collision, 'pose').text = pose
        ET.SubElement(collision, 'geometry').append(ET.fromstring(geometry))
        if surface is not None:
            collision.append(copy.deepcopy(surface))
    target.mkdir(parents=True, exist_ok=True)
    tree.write(target / 'model.sdf', encoding='utf-8', xml_declaration=True)
    (target / 'model.config').write_text(
        f'<?xml version="1.0"?>\n<model>\n  <name>{name}</name>\n'
        '  <version>1.0</version>\n  <sdf version="1.9">model.sdf</sdf>\n'
        '  <description>Iris with primitive collision.</description>\n</model>\n',
        encoding='utf-8')
    return name


def create_gazebo_world(points, step_size=None, lock_step=True, light=False):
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
        ablate = _ablations(light)
        for shape in ('box', 'sphere', 'feet'):
            if f'{shape}col' in ablate:
                model_text = model_text.replace(
                    'model://iris_with_standoffs',
                    f'model://{write_light_iris(shape)}')
        if 'nojsp' in ablate:
            model_text = _drop_plugins(model_text, 'gz-sim-joint-state-publisher-system')
        if 'nolift' in ablate:
            model_text = _drop_plugins(model_text, 'gz-sim-lift-drag-system')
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
    ablate = _ablations(light)
    if 'nosensors' in ablate:
        world = _drop_plugins(world, 'gz-sim-sensors-system')
    if 'nonavsat' in ablate:
        world = _drop_plugins(world, 'gz-sim-navsat-system')
    if 'noaxes' in ablate:
        world = re.sub(r'<model name="axes">.*?</model>\s*', '', world, flags=re.DOTALL)
    if 'noshadow' in ablate:
        world = world.replace('<cast_shadows>true</cast_shadows>',
                              '<cast_shadows>false</cast_shadows>')
    if 'plane' in ablate:
        world = re.sub(r'<include>\s*<uri>model://runway</uri>.*?</include>',
                       GROUND_MODEL, world, flags=re.DOTALL)
    if 'norunway' in ablate:
        world = re.sub(r'<include>\s*<uri>model://runway</uri>.*?</include>', '',
                       world, flags=re.DOTALL)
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
