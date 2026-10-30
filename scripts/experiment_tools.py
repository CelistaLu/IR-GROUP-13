#!/usr/bin/env python3
"""Offline CLI; no ROS, Gazebo launch or truth-based scoring."""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/g13_evaluation'))
from g13_evaluation.run_logs import prepare_run, validate_run, write_plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    plan = sub.add_parser('plan')
    plan.add_argument('--out', required=True)
    prepare = sub.add_parser('prepare-run')
    prepare.add_argument('--root', default=str(ROOT / 'results'))
    prepare.add_argument('--run-id', required=True)
    prepare.add_argument('--strategy', choices=['baseline', 'reassessment'], required=True)
    validate = sub.add_parser('validate')
    validate.add_argument('run_directory')
    args = parser.parse_args()
    try:
        if args.command == 'plan':
            print(f'Planned schedule only: {write_plan(args.out)}')
        elif args.command == 'prepare-run':
            print(f'Prepared, not executed: {prepare_run(args.root, args.run_id, args.strategy)}')
        else:
            print(json.dumps(validate_run(args.run_directory), indent=2))
    except (ValueError, OSError) as exc:
        parser.exit(2, f'ERROR: {exc}\n')


if __name__ == '__main__':
    main()
