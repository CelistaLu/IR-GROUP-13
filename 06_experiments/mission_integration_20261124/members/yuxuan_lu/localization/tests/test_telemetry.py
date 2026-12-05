import csv
import json
import tempfile
import unittest
from pathlib import Path
from g13_localization.telemetry import PendingTransforms, RunLog


class RetryTests(unittest.TestCase):
    def test_delayed_transform_uses_original_sample(self):
        q = PendingTransforms(wait=.4)
        sample = {'image_time': 4.0, 'pose': [1, 2]}
        q.add(sample, 4.1)
        asked = []
        def absent(s): asked.append(s['image_time']); return None
        self.assertEqual(q.poll(4.2, absent), [])
        results = q.poll(4.3, lambda s: ('exact_tf_at', s['image_time']))
        self.assertEqual(asked, [4.0])
        self.assertEqual(results, [(sample, ('exact_tf_at', 4.0), '')])
        self.assertFalse(q.items)

    def test_timeout_and_overflow_are_explicit(self):
        q = PendingTransforms(wait=.4, capacity=1)
        q.add('first', 1)
        self.assertEqual(q.add('second', 1.1), [('first', None, 'tf_queue_overflow')])
        self.assertEqual(q.poll(1.6, lambda _: None), [('second', None, 'tf_unavailable_at_sample_stamp')])

    def test_clock_pause_does_not_consume_simulation_timeout(self):
        q = PendingTransforms(wait=.4); q.add('x', 10)
        for _ in range(100): self.assertEqual(q.poll(10, lambda _: None), [])
        self.assertEqual(len(q.items), 1)

    def test_reversed_clock_invalidates_pending(self):
        q = PendingTransforms(); q.add('x', 10)
        self.assertEqual(q.poll(2, lambda _: 'do not use'), [('x', None, 'clock_reversed_restart_run')])

    def test_stop_drains_without_losing_rows(self):
        q = PendingTransforms(); q.add('a', 1); q.add('b', 1)
        self.assertEqual(q.drain('stopped'), [('a', None, 'stopped'), ('b', None, 'stopped')])
        self.assertFalse(q.items)

    def test_lookup_programming_errors_are_not_hidden(self):
        q = PendingTransforms(); q.add('a', 1)
        def broken(_): raise TypeError('bug')
        with self.assertRaises(TypeError): q.poll(1.1, broken)


class LogTests(unittest.TestCase):
    def test_exclusive_run_directory(self):
        with tempfile.TemporaryDirectory() as d:
            log = RunLog(d, 'run_001')
            with self.assertRaises(FileExistsError): RunLog(d, 'run_001')
            log.finish()

    def test_shutdown_flushes_rows_and_updates_metadata(self):
        with tempfile.TemporaryDirectory() as d:
            log = RunLog(d, 'run_001', {'scenario': 'blocked'})
            writer = log.writer('data.csv', ['stamp', 'reason'])
            writer.writerow([1, 'camera, pending'])
            log.finish('closed', stop_reason='recorder_shutdown', counts={'rows': 1})
            meta = json.loads((log.path / 'metadata.json').read_text())
            self.assertEqual(meta['status'], 'closed')
            self.assertEqual(meta['context']['scenario'], 'blocked')
            self.assertEqual(meta['counts']['rows'], 1)
            with (log.path / 'data.csv').open() as f:
                self.assertEqual(list(csv.reader(f))[1], ['1', 'camera, pending'])
            self.assertFalse((log.path / 'metadata.json.tmp').exists())
            log.finish('wrong_second_status')
            self.assertEqual(json.loads((log.path / 'metadata.json').read_text())['status'], 'closed')

    def test_invalid_status_survives_finalisation(self):
        with tempfile.TemporaryDirectory() as d:
            log = RunLog(d, 'run_002'); log.finish('invalid', stop_reason='clock_reversed_restart_run')
            self.assertEqual(json.loads((log.path / 'metadata.json').read_text())['status'], 'invalid')

    def test_invalid_run_names_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            for name in ('', '../outside', '/tmp/other', 'has space'):
                with self.assertRaises(ValueError): RunLog(d, name)

if __name__ == '__main__': unittest.main()
