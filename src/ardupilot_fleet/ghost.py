"""Ghost Gazebo view: a display-only 3D world that mirrors skysim.

The world holds one static, visual-only Iris per drone (no physics, no
ArduPilot plugin, no sensors). A bridge process (ghost_bridge.py) polls skysim's
REST API and moves each model with Gazebo's pose service. All real physics
stays in skysim, so Gazebo's cost here is rendering only.
"""

import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from .config import BUILD_DIR, GAZEBO_PLUGIN, PROJECT_ROOT

GHOST_WORLD_NAME = 'ghost_fleet'
GHOST_WORLD_PATH = BUILD_DIR / 'ghost_fleet.sdf'
GHOST_MODEL_DIR = BUILD_DIR / 'ghost_models' / 'ghost_iris'
# Resting height of the Iris base over the ground, as in the main world.
REST_Z = 0.195
GHOST_PROCESSES = []


def _visual_only_model():
    """Copy the stock Iris model and keep only its links' poses and visuals."""
    source = GAZEBO_PLUGIN / 'models' / 'iris_with_standoffs' / 'model.sdf'
    tree = ET.parse(source)
    model = tree.getroot().find('model')
    model.set('name', 'ghost_iris')
    for joint in model.findall('joint'):
        model.remove(joint)
    for plugin in model.findall('plugin'):
        model.remove(plugin)
    for link in model.findall('link'):
        for child in list(link):
            if child.tag not in ('pose', 'visual'):
                link.remove(child)
    static = ET.SubElement(model, 'static')
    static.text = 'true'
    GHOST_MODEL_DIR.mkdir(parents=True, exist_ok=True)
    tree.write(GHOST_MODEL_DIR / 'model.sdf', encoding='utf-8', xml_declaration=True)
    (GHOST_MODEL_DIR / 'model.config').write_text(
        '<?xml version="1.0"?>\n<model>\n  <name>ghost_iris</name>\n'
        '  <version>1.0</version>\n  <sdf version="1.9">model.sdf</sdf>\n'
        '  <description>Display-only Iris.</description>\n</model>\n',
        encoding='utf-8')


def create_ghost_world(points):
    """Write the display world; model i starts where skysim spawns vehicle i."""
    _visual_only_model()
    includes = []
    for index, (north, east, _alt, _heading) in enumerate(points):
        # skysim spawn is NED (north, east); Gazebo is x=east, y=north.
        includes.append(
            f'    <include>\n      <uri>model://ghost_iris</uri>\n'
            f'      <name>ghost_{index + 1}</name>\n'
            f'      <pose>{east:.3f} {north:.3f} {REST_Z} 0 0 0</pose>\n'
            f'    </include>')
    world = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{GHOST_WORLD_NAME}">
    <physics name="ghost" type="dart"><max_step_size>0.01</max_step_size></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground">
      <static>true</static>
      <link name="link">
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
          <material><ambient>0.35 0.45 0.35 1</ambient><diffuse>0.35 0.45 0.35 1</diffuse></material>
        </visual>
      </link>
    </model>
{chr(10).join(includes)}
  </world>
</sdf>
"""
    GHOST_WORLD_PATH.write_text(world, encoding='utf-8')
    return GHOST_WORLD_PATH


def launch_ghost(points, api_port=8642):
    """Start the display world (with GUI) and the pose bridge."""
    count = len(points)
    world = create_ghost_world(points)
    env = os.environ.copy()
    env['GZ_VERSION'] = 'harmonic'
    resources = [str(GHOST_MODEL_DIR.parent), str(GAZEBO_PLUGIN / 'models')]
    if env.get('GZ_SIM_RESOURCE_PATH'):
        resources.append(env['GZ_SIM_RESOURCE_PATH'])
    env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(resources)
    print('Starting the ghost Gazebo view (display only).')
    gui = subprocess.Popen(['gz', 'sim', '-r', str(world)], cwd=PROJECT_ROOT,
                           env=env, start_new_session=True)
    GHOST_PROCESSES.append(gui)
    time.sleep(3)
    if gui.poll() is not None:
        raise RuntimeError('Ghost Gazebo exited while starting.')
    # The bridge needs gz-transport's Python bindings, which live in the system
    # Python rather than in ArduPilot's venv, so run it with /usr/bin/python3.
    # The system gz bindings were generated for an older protobuf; the pure-Python
    # implementation avoids the descriptor error on import.
    bridge_env = dict(env, PYTHONPATH=str(PROJECT_ROOT / 'src'),
                      PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION='python')
    bridge = subprocess.Popen(
        ['/usr/bin/python3', '-m', 'ardupilot_fleet.ghost_bridge',
         '--count', str(count),
         '--skysim-port', str(api_port)],
        cwd=PROJECT_ROOT, env=bridge_env, start_new_session=True)
    GHOST_PROCESSES.append(bridge)
    return gui, bridge


def stop_ghost():
    from .sitl import stop_process_group
    for process, name in zip(GHOST_PROCESSES, ('ghost Gazebo', 'ghost bridge')):
        stop_process_group(process, name)
    GHOST_PROCESSES.clear()
