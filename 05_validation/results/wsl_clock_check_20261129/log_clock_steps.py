"""Find per-node backward (and huge forward) jumps of ROS log wall timestamps in launch logs."""
import re, sys
from pathlib import Path
pat = re.compile(r"\[(\d{10}\.\d+)\] \[([^\]]+)\]")
for path in sys.argv[1:]:
    last = {}
    back, fwd = [], []
    for n, line in enumerate(Path(path).read_text(errors="replace").splitlines(), 1):
        m = pat.search(line)
        if not m: continue
        t, node = float(m.group(1)), m.group(2)
        if node in last:
            d = t - last[node][0]
            if d < -0.3: back.append((n, node, round(d, 3)))
            elif d > 600: fwd.append((n, node, round(d, 1)))
        last[node] = (t, n)
    name = Path(path).parent.name
    print(f"{name}: backward>0.3s {len(back)}, forward>600s {len(fwd)}")
    for b in back[:8]: print("   back  line", *b)
    for f in fwd[:3]: print("   fwd   line", *f)
