"""Sample system clock minus monotonic clock; report any step larger than 50 ms."""
import time, sys
dur = float(sys.argv[1])
t0m = time.monotonic(); base = time.time() - t0m; prev = base; steps = []
while time.monotonic() - t0m < dur:
    off = time.time() - time.monotonic()
    if abs(off - prev) > 0.05:
        steps.append((round(time.monotonic() - t0m, 2), round(off - prev, 3)))
    prev = off
    time.sleep(0.02)
print("duration_s", dur, "steps(>50ms)", len(steps))
for s in steps: print("  at %.2f s: system clock stepped %+.3f s" % s)
print("net drift vs monotonic %+.3f s" % (prev - base))
