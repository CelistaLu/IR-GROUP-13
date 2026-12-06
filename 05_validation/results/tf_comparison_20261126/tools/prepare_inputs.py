import difflib
import hashlib
import json
from pathlib import Path
import yaml

root = Path(__file__).resolve().parents[1]
c = root.parents[2]
assert (root/'preflight_passed.json').is_file()
integration = c/'06_experiments/mission_integration_20261124'
source = integration/'members/yuxuan_lu/localization/src/g13_localization/config/slam.yaml'
inputs = root/'inputs'
inputs.mkdir(exist_ok=False)
default = source.read_bytes()
newline = b'\r\n' if b'\r\n' in default else b'\n'
assert default.count(b'    transform_timeout: 0.2') == 1 and b'restamp_tf' not in default
restamp = default.replace(b'    transform_timeout: 0.2', b'    restamp_tf: true'+newline+b'    transform_timeout: 2.0')
paths = {}
for name, data in [('slam_b_default.yaml', default), ('slam_restamp.yaml', restamp)]:
    path = inputs/name
    path.write_bytes(data)
    paths[name] = {'sha256': hashlib.sha256(data).hexdigest(), 'path': str(path)}
a, b = [yaml.safe_load(data)['slam_toolbox']['ros__parameters'] for data in [default, restamp]]
differences = {key: {'default': a.get(key, '(absent; runtime default)'), 'restamp': b.get(key)}
               for key in set(a)|set(b) if a.get(key) != b.get(key)}
assert set(differences) == {'restamp_tf', 'transform_timeout'}
patch = ''.join(difflib.unified_diff(default.decode().splitlines(True), restamp.decode().splitlines(True),
    fromfile='inputs/slam_b_default.yaml', tofile='inputs/slam_restamp.yaml'))
(root/'slam_params.diff').write_text(patch)
script = c/'03_src/ros/g13_mission/scripts/run_live_test.py'
before = (root/'run_live_test_before.py').read_text()
after = script.read_text()
(root/'run_live_test.diff').write_text(''.join(difflib.unified_diff(before.splitlines(True),
    after.splitlines(True), fromfile='before/run_live_test.py', tofile='after/run_live_test.py')))
manifest = json.loads((integration/'teammate_sources_sha256.json').read_text())
changed = [name for name, digest in manifest.items() if
    hashlib.sha256(integration.joinpath(*name.replace('\\', '/').split('/')).read_bytes()).hexdigest() != digest]
assert not changed, changed
runtime = [p for p in (c/'03_src').rglob('*.py') if '__pycache__' not in p.parts]
runtime += [c/'03_src/ros/g13_mission/config/mission.yaml']
runtime_hashes = {str(p.relative_to(c)): hashlib.sha256(p.read_bytes()).hexdigest() for p in runtime}
provenance = {'date_local': '2026-11-26', 'timezone': 'Europe/London',
    'teammate_versions': json.loads((integration/'source_versions.json').read_text()),
    'teammate_files_checked': len(manifest), 'teammate_files_changed': changed,
    'slam_source': str(source), 'slam_files': paths, 'semantic_parameter_diff': differences,
    'c_version': 'local uncommitted 2026-11-26 source; per-file SHA256 below',
    'c_source_sha256': runtime_hashes, 'seed': None, 'seed_controlled': False,
    'formal_order': [f'tf_{condition}_{i:02d}' for i in range(1, 4) for condition in ['default', 'restamp']],
    'diagnostic_order': ['tf_default_diag_01', 'tf_restamp_diag_01'],
    'coverage': {'script': '03_src/frontiers/evaluate_coverage.py', 'resolution_m': .05,
      'reachable_clearance_m': .23, 'alignment': 'world_x = map_x - 2; world_y = map_y'},
    'localization_error': 'Not measured: no run-time ground truth was collected this time, there is no independent ground-truth trajectory, and the existing tools cannot compute localization error from B poses.csv alone.'}
(root/'provenance.json').write_text(json.dumps(provenance, indent=2, ensure_ascii=False))
print(json.dumps({'files': paths, 'diff': differences, 'teammate_files_checked': len(manifest)}, indent=2))
