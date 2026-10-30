"""Synthetic fixtures exercise bookkeeping only, never project result claims."""
import csv
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/g13_evaluation'))
from g13_evaluation.run_logs import EVENT_FIELDS, TARGET_FIELDS, planned_runs, prepare_run, validate_run


class RunLogTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = prepare_run(self.tmp.name, 'synthetic_001', 'baseline')

    def write(self, name, fields, rows):
        with (self.path / name).open('w', newline='') as out:
            writer = csv.writer(out)
            writer.writerow(fields)
            writer.writerows(rows)

    def recorded(self, reason='mission_complete_claimed'):
        meta = json.loads((self.path / 'metadata.json').read_text())
        meta.update(status='recorded', git_commit='a'*40, config_sha256='b'*64,
                    required_ids=[1], time_budget_s=10)
        (self.path / 'metadata.json').write_text(json.dumps(meta))
        self.write('events.csv', EVENT_FIELDS, [
            [5, 'synthetic_001', 'mission_started', ''],
            [15, 'synthetic_001', 'stop_triggered', reason],
            [15.5, 'synthetic_001', 'stopped', ''],
        ])
        self.write('targets.csv', TARGET_FIELDS, [[1, 14, 2, 3, 'map', 'synthetic/image.png']])

    def test_plan_has_18_matched_pairs(self):
        rows = planned_runs()
        self.assertEqual(len(rows), 36)
        self.assertEqual(len({r['run_id'] for r in rows}), 36)
        pairs = {}
        for row in rows:
            pairs.setdefault(row['pair_id'], []).append(row)
        self.assertEqual(len(pairs), 18)
        for pair in pairs.values():
            self.assertEqual({r['strategy'] for r in pair}, {'baseline', 'reassessment'})
            for key in ('layout', 'start_index', 'measurement_noise_seed'):
                self.assertEqual(pair[0][key], pair[1][key])

    def test_prepared_run_is_not_results(self):
        with self.assertRaisesRegex(ValueError, 'not been recorded'):
            validate_run(self.path)

    def test_existing_run_not_overwritten(self):
        with self.assertRaises(FileExistsError):
            prepare_run(self.tmp.name, 'synthetic_001', 'baseline')

    def test_invalid_run_path(self):
        with self.assertRaises(ValueError):
            prepare_run(self.tmp.name, '../escape', 'baseline')

    def test_timing_and_no_success_claim(self):
        self.recorded()
        report = validate_run(self.path)
        self.assertEqual(report['task_elapsed_s'], 10)
        self.assertEqual(report['stop_response_s'], .5)
        self.assertIsNone(report['evaluated_success'])

    def test_timeout_without_targets_is_valid_failed_run(self):
        self.recorded('time_limit')
        self.write('targets.csv', TARGET_FIELDS, [])
        self.assertEqual(validate_run(self.path)['end_reason'], 'time_limit')

    def test_completion_without_targets_rejected(self):
        self.recorded()
        self.write('targets.csv', TARGET_FIELDS, [])
        with self.assertRaisesRegex(ValueError, 'without all target records'):
            validate_run(self.path)

    def test_duplicate_target_rejected(self):
        self.recorded()
        self.write('targets.csv', TARGET_FIELDS, [[1, 14, 2, 3, 'map', 'image.png']]*2)
        with self.assertRaisesRegex(ValueError, 'duplicate'):
            validate_run(self.path)

    def test_nan_coordinate_rejected(self):
        self.recorded()
        self.write('targets.csv', TARGET_FIELDS, [[1, 14, 'nan', 3, 'map', 'image.png']])
        with self.assertRaisesRegex(ValueError, 'non-finite'):
            validate_run(self.path)

    def test_clock_reset_rejected(self):
        self.recorded()
        self.write('events.csv', EVENT_FIELDS, [
            [5, 'synthetic_001', 'mission_started', ''],
            [3, 'synthetic_001', 'stop_triggered', 'fault_abort'],
            [4, 'synthetic_001', 'stopped', ''],
        ])
        with self.assertRaisesRegex(ValueError, 'monotonic'):
            validate_run(self.path)

    def test_missing_stop_confirmation_rejected(self):
        self.recorded()
        self.write('events.csv', EVENT_FIELDS, [
            [5, 'synthetic_001', 'mission_started', ''],
            [15, 'synthetic_001', 'stop_triggered', 'time_limit'],
        ])
        with self.assertRaisesRegex(ValueError, 'exactly one stopped'):
            validate_run(self.path)


if __name__ == '__main__':
    unittest.main()
