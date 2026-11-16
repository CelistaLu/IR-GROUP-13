"""ROS-independent telemetry storage and bounded exact-time TF retries."""
from collections import deque
import csv
import json
import math
from pathlib import Path
import re


class PendingTransforms:
    def __init__(self, wait=0.4, capacity=500):
        if not math.isfinite(wait) or wait <= 0 or capacity < 1:
            raise ValueError('invalid TF wait or capacity')
        self.wait, self.capacity = wait, capacity
        self.items = deque()

    def add(self, sample, now):
        rejected = []
        if len(self.items) >= self.capacity:
            old, _ = self.items.popleft()
            rejected.append((old, None, 'tf_queue_overflow'))
        self.items.append((sample, now))
        return rejected

    def poll(self, now, lookup):
        results = []
        for _ in range(len(self.items)):
            sample, queued = self.items.popleft()
            if now < queued:
                results.append((sample, None, 'clock_reversed_restart_run'))
                continue
            # lookup must request the sample's original timestamp. None means
            # temporarily unavailable; programming errors must propagate.
            transform = lookup(sample)
            if transform is not None:
                results.append((sample, transform, ''))
            elif now - queued >= self.wait:
                results.append((sample, None, 'tf_unavailable_at_sample_stamp'))
            else:
                self.items.append((sample, queued))
        return results

    def drain(self, reason):
        result = [(sample, None, reason) for sample, _ in self.items]
        self.items.clear()
        return result


class RunLog:
    """Exclusive directories and atomic metadata. 'closed' is not mission success."""
    def __init__(self, root, run_id, context=None):
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,79}', run_id):
            raise ValueError('supply a new simple run_id')
        self.path = Path(root).expanduser() / run_id
        self.path.mkdir(parents=True, exist_ok=False)
        self.files = []
        self.closed = False
        self.metadata = {'run_id': run_id, 'status': 'recording',
                         'context': context or {},
                         'note': 'B telemetry; not mission success or truth coverage'}
        self.write_metadata()

    def write_metadata(self):
        temp = self.path / 'metadata.json.tmp'
        temp.write_text(json.dumps(self.metadata, indent=2, allow_nan=False) + '\n')
        temp.replace(self.path / 'metadata.json')

    def writer(self, name, fields):
        f = (self.path / name).open('x', newline='')
        self.files.append(f)
        writer = csv.writer(f)
        writer.writerow(fields)
        f.flush()
        return writer

    def flush(self):
        for f in self.files:
            f.flush()

    def finish(self, status='closed', **details):
        if self.closed:
            return
        self.flush()
        for f in self.files:
            f.close()
        self.metadata.update(details)
        self.metadata['status'] = status
        self.write_metadata()
        self.closed = True
