import sys, time, numpy as np
from dataclasses import replace
src, run = sys.argv[1], sys.argv[2]
sys.path.insert(0, src + "/frontiers")
import wall_view as wv
data = np.load(run + "/final_map.npy")
args = (data, 0.05000000074505806, (-1.5919207902178867, -5.100131678870001, 0.0), (8.946, 0.297))
for label, params in (("cache only (spacing 0, overlap 1)", dict(seed_spacing_m=0., max_target_overlap=1.)),
                      ("cache + seeds (overlap 1)", dict(max_target_overlap=1.)),
                      ("defaults", {})):
    v = wv.WallViews(replace(wv.WallSettings(), **params)); v.update_map(*args)
    t = time.perf_counter(); c = v.candidates(args[3]); dt = time.perf_counter() - t
    t = time.perf_counter(); c2 = v.candidates(args[3]); dt2 = time.perf_counter() - t
    print(f"{label:36s} {len(c):5d} candidates  first {dt:.2f}s  repeat {dt2:.2f}s  best gain {c[0].expected_wall_length_m:.2f}")
