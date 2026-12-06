"""Check the submitted integration tree or export the historical teammate sources."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[4]
INTEGRATION = ROOT / '06_experiments/mission_integration_20261124'
SOURCES = [
    ('60116eed03f242f57ea114999730e0f89f1ab53d', '.',
     ['members/yuxuan_lu/localization', 'members/sheng_lin/simulation']),
    ('6306b80a61f9e86d7f803a6d7b9be2dfcb774863', 'a_live',
     ['members/sheng_lin/simulation/vision']),
    ('18ed6efe2099808f5b1ee6701513974aa84a7e07', 'a_live_continuous',
     ['members/sheng_lin/simulation/vision']),
]


def export_sources(repo, destination):
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        tree = Path(tmp) / 'integration'
        for revision, subdir, paths in SOURCES:
            output = tree / subdir
            output.mkdir(parents=True, exist_ok=True)
            archive = subprocess.check_output(
                ['git', '-c', 'core.autocrlf=false', '-C', str(repo), 'archive', revision, *paths])
            with tarfile.open(fileobj=io.BytesIO(archive)) as stream:
                stream.extractall(output, filter='data')
        manifest = {p.relative_to(tree).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
                    for p in sorted(tree.rglob('*')) if p.is_file()}
        versions = {subdir: revision for revision, subdir, _ in SOURCES}
        (tree / 'teammate_sources_sha256.json').write_bytes(json.dumps(manifest, indent=2).encode())
        (tree / 'source_versions.json').write_bytes(json.dumps(versions, indent=2).encode())
        tree.rename(destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-repo', type=Path, help='Git clone containing the three original pinned commits')
    parser.add_argument('--destination', type=Path, default=INTEGRATION,
                        help='new directory for a historical export')
    args = parser.parse_args()
    if args.source_repo:
        if args.destination.exists():
            parser.error('historical export requires a new --destination')
        export_sources(args.source_repo, args.destination)
        print('Exported original teammate sources to', args.destination)
    else:
        if args.destination != INTEGRATION:
            parser.error('specify --source-repo to export to a new directory')
        sys.path.insert(0, str(ROOT / 'tools'))
        from source_integrity import verify_teammate_sources
        verify_teammate_sources(INTEGRATION)
        print('Verified submitted teammate sources in', INTEGRATION)


if __name__ == '__main__':
    main()
