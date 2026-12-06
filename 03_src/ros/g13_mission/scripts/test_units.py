"""Run isolated suites and retain full stdout/stderr plus real pass/fail counts."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

c_root = Path(__file__).resolve().parents[4]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output-dir', type=Path, default=c_root/'05_validation/results/mission_node_20261124',
                    help='directory for individual suite logs and unit_suites.json')
output = parser.parse_args().output_dir
output.mkdir(parents=True, exist_ok=True)
reports = []
for name, path in [('mission_control', c_root/'03_src/mission_control'),
                   ('frontiers', c_root/'03_src/frontiers'),
                   ('target_register', c_root/'03_src/target_register'),
                   ('mission_adapter', c_root/'03_src/ros/g13_mission/tests')]:
    command = [sys.executable, '-B', '-m', 'unittest', 'discover', '-s', str(path), '-p', 'test_*.py', '-v']
    result = subprocess.run(command, capture_output=True, text=True)
    text = result.stdout+result.stderr
    (output/('unit_'+name+'.txt')).write_text(text)
    reports.append({'suite': name, 'exit_code': result.returncode, 'log': 'unit_'+name+'.txt'})
    print(name, text[-200:], flush=True)
(output/'unit_suites.json').write_text(json.dumps(reports, indent=2))
raise SystemExit(any(r['exit_code'] for r in reports))
