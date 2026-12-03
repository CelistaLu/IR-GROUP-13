#!/usr/bin/env python3
"""Adapt only C's pinned test entry point to A's one anonymous detector."""
import argparse
import difflib
import hashlib
import json
from pathlib import Path

C_HARNESS_SHA256 = '79e6fba8b595316f489531ae96e1d8ef722c052eeda7cc69f6d78ae93d84b877'


def adapt(source):
    start = source.index('        report.update(scene=args.scene, association_mode=association_mode,')
    end = source.index("    if args.test == 'mvp':", start)
    replacement = '''        report.update(scene=args.scene, association_mode=association_mode,
                      inventory_path=str(inventory_path), required_class_counts=dict(counts),
                      expected_registered_ids=sorted(f'C_{label}_{i}' for label, count in counts.items()
                                                     for i in range(1, count+1)),
                      detector_id_semantics='Anonymous A observations; only C assigns instance IDs after mapping.')
        detector_commands.append(('detector_continuous',
            [sys.executable, str(a_sim/'vision/sign_detection_node.py'), '--ros-args',
             '-r', '__node:=sign_detector_continuous',
             '-p', 'use_sim_time:=true',
             '-p', 'evidence_dir:='+str(logs/'images')]))
        report['detector_commands'] = dict(detector_commands)
'''
    return source[:start] + replacement + source[end:]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--c-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    original = args.c_root/'03_src/ros/g13_mission/scripts/run_live_test.py'
    raw = original.read_bytes()
    if hashlib.sha256(raw).hexdigest() != C_HARNESS_SHA256:
        raise SystemExit('C test harness differs from pinned source; refusing an unreviewed adapter')
    text = raw.decode('utf-8')
    modified = adapt(text)
    compile(modified, 'run_continuous_test.py', 'exec')
    destination = original.with_name('run_continuous_test.py')
    with destination.open('x') as stream:
        stream.write(modified)
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/'c_harness.diff').write_text(''.join(difflib.unified_diff(
        text.splitlines(keepends=True), modified.splitlines(keepends=True),
        fromfile='pinned_C/run_live_test.py', tofile='isolated/run_continuous_test.py')))
    (args.output/'harness_manifest.json').write_text(json.dumps(dict(
        c_commit='b66dd8a2eaf135e59f0d1cda3b27be0b9c0cff2b',
        original_sha256=C_HARNESS_SHA256,
        adapted_sha256=hashlib.sha256(destination.read_bytes()).hexdigest(),
        runtime_changes=False, adapter=str(destination)), indent=2)+'\n')
    (args.output/'run_continuous_test.py').write_text(modified)
    print(destination)


if __name__ == '__main__':
    main()
