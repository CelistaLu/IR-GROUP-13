"""Audit the full installed and source module sets, including newly added files."""
import hashlib
import json
from pathlib import Path
import sys


here = Path(__file__).resolve().parent
c = here.parents[2]
ros = c / '03_src/ros/g13_mission'
prefix = c / '06_experiments/mission_integration_20261124/members/yuxuan_lu/localization/install/g13_mission'
site, = (prefix / 'lib').glob('python*/site-packages')
rows = []


def compare(name, src, installed):
    def digest(path):
        return hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None
    original, actual = digest(src), digest(installed)
    rows.append(dict(file=name, source_sha256=original, installed_sha256=actual,
                     match=original is not None and original == actual))


for package, source in {'g13_mission': ros / 'g13_mission',
                        'g13_mission_logic': c / '03_src/mission_control',
                        'g13_frontiers': c / '03_src/frontiers',
                        'g13_target_register': c / '03_src/target_register'}.items():
    names = {f.name for folder in (source, site / package) for f in folder.glob('*.py')}
    for name in sorted(names):
        compare(f'{package}/{name}', source / name, site / package / name)
for name in ('config/mission.yaml', 'launch/mission.launch.py', 'package.xml'):
    compare(name, ros / name, prefix / 'share/g13_mission' / name)
failed = [row['file'] for row in rows if not row['match']]
with (here / sys.argv[1]).open('x', encoding='utf-8') as out:
    json.dump(dict(count=len(rows), mismatched=failed, rows=rows), out, indent=2)
print(f'{len(rows)} source / installed file pairs, mismatches {failed}')
sys.exit(bool(failed))
