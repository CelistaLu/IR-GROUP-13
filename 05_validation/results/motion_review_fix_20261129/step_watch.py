"""Passive: print every system-clock step over 50 ms as it happens, until killed."""
import time

previous = time.time() - time.monotonic()
start = time.monotonic()
print('watch started', flush=True)
while True:
    offset = time.time() - time.monotonic()
    if abs(offset - previous) > .05:
        print('at %.2f s: system clock stepped %+.3f s' % (time.monotonic() - start, offset - previous), flush=True)
    previous = offset
    time.sleep(.02)
