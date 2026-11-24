"""Reproducible headless test of the unchanged C frontier implementation."""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

project = Path(__file__).resolve().parents[2]
c = project / 'C_Exploration_Mission'
source = project / 'sheng_lin/A_simulation_20261118/members/sheng_lin/simulation'
frontiers = c / '03_src/frontiers'
output = c / '05_validation/results' / (sys.argv[1] if len(sys.argv) > 1 else 'blocked_20261118_run1')
output.mkdir(exist_ok=False)
inputs = output / 'inputs'
inputs.mkdir()
alias = Path(tempfile.mkdtemp(prefix='ir_blocked_'))
(alias / 'simulation').symlink_to(source)
(alias / 'c').symlink_to(c)
(alias / 'output').symlink_to(output)
os.environ.update(ROS_DOMAIN_ID='108', GZ_PARTITION=output.name,
                  LIBGL_ALWAYS_SOFTWARE='1', LP_NUM_THREADS='2', QT_QPA_PLATFORM='offscreen')
os.environ['GZ_SIM_RESOURCE_PATH'] = str(alias / 'simulation/models') + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', '')
world = source / 'config/underground_blocked.sdf.xacro'
files = [world, source / 'config/tb3_rgb.sdf.xacro', c / '04_config/frontier_nav_tf.yaml']
files += list(frontiers.glob('*.py'))
hashes = {}
for path in files:
    data = path.read_bytes()
    hashes[str(path.relative_to(project))] = hashlib.sha256(data).hexdigest()
    (inputs / path.name).write_bytes(data)
# A disables pose broadcasting in headless mode. Keep that plugin for the
# evaluation-only recorder without launching a GUI or changing any geometry.
ET.register_namespace('xacro', 'http://www.ros.org/wiki/xacro')
tree = ET.parse(world)
element = tree.getroot().find('world')
for conditional in list(element):
    if conditional.tag.endswith('unless'):
        for child in list(conditional):
            if child.get('name') == 'gz::sim::systems::SceneBroadcaster':
                element.append(child)
        element.remove(conditional)
runtime_world = inputs / 'blocked_headless.sdf.xacro'
tree.write(runtime_world, encoding='utf-8', xml_declaration=True)
manifest = dict(commit=subprocess.check_output(['git', '-C', str(source), 'rev-parse', 'HEAD'], text=True).strip(),
    branch='features/A_simulation', source='https://github.com/CelistaLu/IR-GROUP-13',
    budget_wall_s=600, goal_timeout_s=60, spawn_world=[-4.5, 0, 0],
    gui=False, ros_domain_id=108, gz_partition=output.name, explicit_random_seed=None,
    source_sha256=hashes, runtime_world_change='Enable SceneBroadcaster only for evaluation pose stream; geometry unchanged',
    alignment='world_x=map_x-4.5, world_y=map_y; fixed spawn alignment, no fitted registration')
(inputs / 'protocol.json').write_text(json.dumps(manifest, indent=2))
sys.path.insert(0, str(frontiers))
from evaluate_layout import scene_rectangles, raster_reference
rectangles, names = scene_rectangles(str(world))
x, y, walls, inside, safe, extent = raster_reference(rectangles, (-4.5, 0))
reference = dict(collision_count=len(names), connected_interior_m2=float(inside.sum() * .0025),
                 reachable_center_m2=float(safe.sum() * .0025))
for name, px, py in [('north_valve', 0, 5.1), ('spawn', -4.5, 0)]:
    import numpy as np
    row, col = np.unravel_index(np.argmin((x-px)**2+(y-py)**2), x.shape)
    reference[name] = dict(in_connected_interior=bool(inside[row, col]), reachable_center=bool(safe[row, col]))
(inputs / 'reference_geometry.json').write_text(json.dumps(reference, indent=2))
assert not reference['north_valve']['in_connected_interior']

processes = []
handles = []
def start(args, log):
    handle = (output / log).open('w')
    handles.append(handle)
    process = subprocess.Popen(args, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(process)
    return process

def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=25)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try: process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()

status = {}
try:
    sim = start(['ros2', 'launch', 'nav2_bringup', 'tb3_simulation_launch.py',
        'slam:=True', 'use_sim_time:=True', 'x_pose:=-4.5', 'y_pose:=0.0',
        'headless:=True', 'use_rviz:=False', 'use_composition:=False',
        f'params_file:={alias}/c/04_config/frontier_nav_tf.yaml',
        f'world:={alias}/output/inputs/blocked_headless.sdf.xacro',
        f'robot_sdf:={alias}/simulation/config/tb3_rgb.sdf.xacro'], 'scene.log')
    ready_deadline = time.monotonic() + 100
    while time.monotonic() < ready_deadline:
        if sim.poll() is not None: raise RuntimeError('Scene launch exited; see scene.log')
        if 'Managed nodes are active' in (output / 'scene.log').read_text(errors='replace'): break
        time.sleep(1)
    else: raise RuntimeError('Navigation readiness timeout')
    print('Scene and navigation ready', flush=True)
    subprocess.run(['python3', str(frontiers / 'check_tf_parameters.py'), str(output / 'tf_parameters.json')], check=True, timeout=70)
    truth = start(['python3', str(frontiers / 'record_truth.py'), str(output / 'truth.jsonl'), '680'], 'truth_recorder.log')
    time.sleep(3)
    if not (output / 'truth.jsonl').exists() or not (output / 'truth.jsonl').stat().st_size:
        raise RuntimeError('Truth recording unavailable; no exploration started')
    explorer = start(['python3', str(frontiers / 'baseline_explorer.py'), '--output', str(output / 'exploration'),
                      '--budget', '600', '--goal-timeout', '60'], 'explorer.log')
    print('Exploration running; logs: ' + str(output), flush=True)
    status['explorer_exit'] = explorer.wait(timeout=660)
    # Validate rest while physics is still running.
    import rclpy
    from nav_msgs.msg import Odometry
    rclpy.init()
    node = rclpy.create_node('blocked_stop_audit')
    speeds = []
    node.create_subscription(Odometry, '/odom', lambda m: speeds.append(dict(
        linear=m.twist.twist.linear.x, angular=m.twist.twist.angular.z)), 10)
    end = time.monotonic() + 5
    while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=.1)
    node.destroy_node(); rclpy.shutdown()
    (output / 'stopped_velocity.json').write_text(json.dumps(speeds, indent=2))
    print('Exploration ended; stop samples=' + str(len(speeds)), flush=True)
finally:
    for process in reversed(processes): stop(process)
    for handle in handles: handle.close()
    status['inputs_unchanged'] = all(hashlib.sha256((project / p).read_bytes()).hexdigest() == h for p, h in hashes.items())
    (output / 'process_status.json').write_text(json.dumps(status, indent=2))
    print('Owned test processes stopped', flush=True)

subprocess.run(['python3', str(frontiers / 'evaluate_layout.py'), str(output / 'exploration'), str(world),
                '--truth', str(output / 'truth.jsonl')], check=True)
subprocess.run(['python3', str(frontiers / 'evaluate_efficiency.py'), str(output / 'exploration')], check=True)
print('TEST FINISHED', flush=True)
