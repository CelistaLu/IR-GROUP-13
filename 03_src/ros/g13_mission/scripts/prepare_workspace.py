"""Materialize pinned read-only teammate sources from the existing review clone."""
import hashlib
import io
import json
from pathlib import Path
import subprocess
import tarfile

c_root = Path(__file__).resolve().parents[4]
repo = c_root.parent / '.repo_review/IR-GROUP-13.git'
destination = c_root / '06_experiments/mission_integration_20261124'
destination.mkdir(parents=True, exist_ok=False)
sources = [
    # B feature/b-runtime-id-evaluation after PR #8 (S1 slam.yaml, empty-ID detections).
    # members/sheng_lin/simulation is byte-identical to the earlier pin f688e69.
    ('60116eed03f242f57ea114999730e0f89f1ab53d', destination,
     ['members/yuxuan_lu/localization', 'members/sheng_lin/simulation']),
    ('6306b80a61f9e86d7f803a6d7b9be2dfcb774863', destination / 'a_live',
     ['members/sheng_lin/simulation/vision']),
    # Continuous detector for --detector continuous (A features/A_vision_continuous).
    ('18ed6efe2099808f5b1ee6701513974aa84a7e07', destination / 'a_live_continuous',
     ['members/sheng_lin/simulation/vision']),
]
manifest = {}
for revision, output, paths in sources:
    output.mkdir(parents=True, exist_ok=True)
    archive = subprocess.check_output(['git', '-C', str(repo), 'archive', revision, *paths])
    with tarfile.open(fileobj=io.BytesIO(archive)) as stream:
        stream.extractall(output, filter='data')
    for path in output.rglob('*'):
        if path.is_file():
            manifest[str(path.relative_to(destination))] = hashlib.sha256(path.read_bytes()).hexdigest()
(destination / 'teammate_sources_sha256.json').write_text(json.dumps(manifest, indent=2))
(destination / 'source_versions.json').write_text(json.dumps({str(out.relative_to(destination)): rev
    for rev, out, paths in sources}, indent=2))
print(destination)
