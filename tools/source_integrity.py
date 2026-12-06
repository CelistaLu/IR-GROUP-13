"""Verify the delivered sources against the formal pins and the named packaging edits."""
import hashlib
import json
from pathlib import Path


FREEZE = Path(__file__).resolve().parents[1] / '05_validation/results/c_freeze_20261203_v4'
INTEGRATION = Path('06_experiments/mission_integration_20261124')


def submission_hashes(frozen, group):
    changes = json.loads((FREEZE / 'submission_source_changes.json').read_bytes())[group]
    unknown = changes.keys() - frozen.keys()
    if unknown:
        raise ValueError(f'Packaging changes refer to unpinned files: {sorted(unknown)}')
    return frozen | changes


def verify_teammate_sources(integration: Path):
    recorded = json.loads((integration / 'teammate_sources_sha256.json').read_bytes())
    frozen = {name.replace('\\', '/'): digest for name, digest in recorded.items()}
    for name, expected in submission_hashes(frozen, 'teammate_source_sha256').items():
        path = integration / name
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() == expected:
            continue
        # Some original hashes were recorded on a Windows checkout.
        if path.suffix not in {'.png', '.pgm'} and b'\0' not in data:
            lf = data.replace(b'\r\n', b'\n')
            if expected in (hashlib.sha256(lf).hexdigest(),
                            hashlib.sha256(lf.replace(b'\n', b'\r\n')).hexdigest()):
                continue
        raise ValueError(f'Teammate SHA256 mismatch: {name}')


def verify_submission_sources(root: Path):
    frozen = json.loads((FREEZE / 'c_freeze_manifest.json').read_bytes())['mission_source_sha256']
    expected = submission_hashes(frozen, 'c_source_sha256')
    sources = {p.relative_to(root).as_posix() for p in (root / '03_src').rglob('*.py')}
    if sources != expected.keys():
        raise ValueError(f'C source inventory differs: {sorted(sources ^ expected.keys())}')
    for name, digest in expected.items():
        if hashlib.sha256((root / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f'C source SHA256 mismatch: {name}')
    verify_teammate_sources(root / INTEGRATION)
