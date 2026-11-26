"""Build only C, compare installed files byte for byte, then gate on all tests."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[1]
c = root.parents[2]
workspace = c/'06_experiments/mission_integration_20261124/members/yuxuan_lu/localization'
package = c/'03_src/ros/g13_mission'

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def snapshot():
    paths = [c/'01_planning/work_progress.md']
    paths += list((c/'03_src').rglob('*'))
    paths += list((workspace/'src').rglob('*'))
    for name in ['g13_localization', 'g13_interfaces']:
        paths += list((workspace/'install'/name).rglob('*'))
    return {str(p.relative_to(c)): sha(p) for p in paths if p.is_file()
            and '__pycache__' not in p.parts and p.suffix != '.pyc'}

(root/'before_sha256.json').write_text(json.dumps(snapshot(), indent=2))
command = ['bash', str(package/'scripts/rebuild.sh')]
with (root/'build.log').open('x') as log:
    build = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
print('build exit:', build.returncode, flush=True)
if build.returncode:
    raise SystemExit(build.returncode)

install = workspace/'install/g13_mission'
site = install/f'lib/python{sys.version_info.major}.{sys.version_info.minor}/site-packages'
mapping = {'g13_mission': package/'g13_mission', 'g13_mission_logic': c/'03_src/mission_control',
           'g13_frontiers': c/'03_src/frontiers', 'g13_target_register': c/'03_src/target_register'}
pairs = [(p, site/name/p.relative_to(source)) for name, source in mapping.items()
         for p in source.rglob('*.py') if '__pycache__' not in p.parts]
pairs += [(package/name, install/'share/g13_mission'/name) for name in
          ['package.xml', 'config/mission.yaml', 'launch/mission.launch.py']]
pairs += [(package/'resource/g13_mission', install/'share/ament_index/resource_index/packages/g13_mission')]
rows = [{'source': str(a), 'installed': str(b), 'source_sha256': sha(a),
         'installed_sha256': sha(b) if b.is_file() else None} for a, b in pairs]
for row in rows:
    row['equal'] = row['source_sha256'] == row['installed_sha256']
extras = [str(p) for name, source in mapping.items() for p in (site/name).rglob('*.py')
          if '__pycache__' not in p.parts and not (source/p.relative_to(site/name)).is_file()]
(root/'installed_files.json').write_text(json.dumps({'files': rows, 'extra_python_files': extras}, indent=2))
print('installed comparisons:', len(rows), 'mismatches:', sum(not r['equal'] for r in rows),
      'extras:', len(extras), flush=True)
if not all(r['equal'] for r in rows) or extras:
    raise SystemExit('STOP: installed/source mismatch')

reports = []
for name, path, expected in [('mission_control', c/'03_src/mission_control', 60),
    ('frontiers', c/'03_src/frontiers', 41), ('target_register', c/'03_src/target_register', 16),
    ('mission_adapter', package/'tests', 42)]:
    command = [sys.executable, '-B', '-m', 'unittest', 'discover', '-s', str(path), '-p', 'test_*.py', '-v']
    result = subprocess.run(command, capture_output=True, text=True)
    output = result.stdout+result.stderr
    (root/f'unit_{name}.txt').write_text(output)
    import re
    match = re.search(r'Ran (\d+) tests?', output)
    count = int(match.group(1)) if match else None
    ok = result.returncode == 0 and count == expected and 'skipped=' not in output
    reports.append({'suite': name, 'count': count, 'expected': expected, 'exit_code': result.returncode,
                    'passed_gate': ok, 'command': command})
    print(name, output[-220:], flush=True)
(root/'unit_suites.json').write_text(json.dumps(reports, indent=2))
if not all(r['passed_gate'] for r in reports):
    raise SystemExit('STOP: a test failed, was skipped, or count differs')
(root/'preflight_passed.json').write_text(json.dumps({'tests': sum(r['count'] for r in reports),
    'installed_files_equal': len(rows), 'build_command': ['bash', str(package/'scripts/rebuild.sh')]}, indent=2))
