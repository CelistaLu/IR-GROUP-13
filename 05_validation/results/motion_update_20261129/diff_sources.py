"""Make a source-only unified diff from the before snapshot and audit protected inputs."""
import difflib
import hashlib
import json
from pathlib import Path


here = Path(__file__).resolve().parent
c = here.parents[2]
before = here/'before'
paths = set()
for root in (c,before):
    for folder in ('03_src','04_config'):
        paths.update(p.relative_to(root) for p in (root/folder).rglob('*')
                     if p.is_file() and '__pycache__' not in p.parts and p.suffix != '.pyc')
changes, chunks = [], []
for relative in sorted(paths):
    original, current = before/relative, c/relative
    a = original.read_bytes() if original.is_file() else None
    b = current.read_bytes() if current.is_file() else None
    if a == b:
        continue
    path = relative.as_posix()
    changes.append(dict(file=path,before_sha256=hashlib.sha256(a).hexdigest() if a is not None else None,
                        after_sha256=hashlib.sha256(b).hexdigest() if b is not None else None))
    chunks.append(f'diff --git a/{path} b/{path}\n')
    if a is None:
        chunks.append('new file mode 100644\n')
    old, new = [(s or b'').decode('utf-8').splitlines(keepends=True) for s in (a,b)]
    for line in difflib.unified_diff(old,new,'a/'+path if a is not None else '/dev/null',
                                     'b/'+path if b is not None else '/dev/null'):
        chunks.append(line if line.endswith('\n') else line+'\n\\ No newline at end of file\n')
(here/'source.diff').write_bytes(''.join(chunks).encode('utf-8'))
refs=json.loads((here/'reference_hashes.json').read_text(encoding='utf-8-sig'))
bad=[row['path'] for row in refs if hashlib.sha256((c/row['path']).read_bytes()).hexdigest()!=row['sha256'].lower()]
(here/'change_manifest.json').write_text(json.dumps(dict(changes=changes,protected_checked=len(refs),
                                              protected_changes=bad),indent=2),encoding='utf-8')
print(f'{len(changes)} changed source files, {len(refs)} protected files checked; mismatches {bad}')
if bad:
    raise SystemExit(1)
