#!/usr/bin/env python3
"""Static package consistency checks. Does not replace a colcon build."""
import ast
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main():
    errors = []
    package_dirs = list((ROOT / 'src').glob('*/package.xml'))
    if len(package_dirs) != 6:
        errors.append('Expected six ROS packages')
    for path in package_dirs:
        package = ET.parse(path).getroot()
        name = package.findtext('name')
        if name != path.parent.name:
            errors.append(f'{path}: name mismatch')
        if package.findtext('export/build_type') == 'ament_python':
            for required in ('setup.py', 'setup.cfg', f'resource/{name}', f'{name}/__init__.py'):
                if not (path.parent / required).is_file():
                    errors.append(f'{name}: missing {required}')
    for path in list((ROOT / 'src').rglob('*.py')) + list((ROOT / 'scripts').glob('*.py')) + list((ROOT / 'tests').glob('*.py')):
        try:
            ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
        except SyntaxError as exc:
            errors.append(str(exc))
    interfaces = ROOT / 'src/g13_interfaces'
    cmake = (interfaces / 'CMakeLists.txt').read_text()
    for msg in (interfaces / 'msg').glob('*.msg'):
        if f'"msg/{msg.name}"' not in cmake:
            errors.append(f'{msg.name} not registered with rosidl')
    config = json.loads((ROOT / 'src/g13_bringup/config/mission.example.json').read_text())
    if config.get('use_sim_time') is not True or config.get('status') != 'uncalibrated_template':
        errors.append('Template clock/status changed unexpectedly')
    if errors:
        print('\n'.join(errors), file=sys.stderr)
        return 1
    print('Scaffold static checks passed; ROS build and robot behavior are separate checks.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
