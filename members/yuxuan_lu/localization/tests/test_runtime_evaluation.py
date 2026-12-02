import csv
import itertools
import json
import math
import os
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import unittest
from g13_localization.evaluation import score_targets


class RuntimeEvaluationTests(unittest.TestCase):
    alignment = dict(x=0, y=0, z=0, yaw=0)

    def truth(self, key, x, label='VALVE', y=0, z=0):
        return dict(id=key, frame='world', position=[x, y, z], **{'class': label})

    def row(self, key, x, label='VALVE', y=0, z=0):
        return dict(target_id=key, class_label=label, frame_id='map', x=x, y=y, z=z,
                    stamp=3.0, image_ref=key+'.png')

    def score(self, rows, truth, tolerance=.1, **kwargs):
        return score_targets(rows, truth, self.alignment, tolerance, **kwargs)

    def mapping(self, result):
        return {r['target_id']: r['matched_truth_id'] for r in result['targets']}

    def test_reversed_discovery_order_preserves_runtime_ids(self):
        truth = [self.truth('loop_sign_valve_02', 0), self.truth('loop_sign_valve_03', 2)]
        records = [self.row('C_VALVE_1', 2.03), self.row('C_VALVE_2', -.02)]
        result = self.score(records, truth)
        self.assertTrue(result['all_required_targets_correct'])
        self.assertEqual(self.mapping(result), {'C_VALVE_1': 'loop_sign_valve_03', 'C_VALVE_2': 'loop_sign_valve_02'})

    def test_truth_looking_ids_do_not_override_positions(self):
        truth = [self.truth('V0', 0), self.truth('V1', 2)]
        result = self.score([self.row('V0', 2), self.row('V1', 0)], truth)
        self.assertEqual(self.mapping(result), {'V0': 'V1', 'V1': 'V0'})

    def test_global_assignment_avoids_greedy_lost_match(self):
        truth = [self.truth('T0', 0), self.truth('T1', .1)]
        records = [self.row('C_A', .04), self.row('C_B', -.05)]
        result = self.score(records, truth, .07)
        self.assertEqual(result['correct_unique_targets'], 2)
        self.assertEqual(self.mapping(result), {'C_A': 'T1', 'C_B': 'T0'})

    def test_equal_cost_ties_do_not_depend_on_input_order(self):
        truth = [self.truth('T0', 0), self.truth('T1', 1)]
        records = [self.row('C_B', .5), self.row('C_A', .5)]
        a = self.score(records, truth, 1)
        b = self.score(records[::-1], truth[::-1], 1)
        self.assertEqual(self.mapping(a), self.mapping(b))
        self.assertEqual(len(set(self.mapping(a).values())), 2)

    def test_duplicate_physical_board_with_distinct_ids_is_extra(self):
        result = self.score([self.row('C1', 0), self.row('C2', 0)], [self.truth('T', 0)])
        self.assertEqual(result['correct_unique_targets'], 1)
        self.assertEqual(result['false_positive_count'], 1)
        self.assertFalse(result['all_required_targets_correct'])
        self.assertEqual(result['precision'], .5)
        self.assertAlmostEqual(result['f1'], 2/3)

    def test_bad_class_or_out_of_gate_counts_both_fp_and_fn(self):
        for record in [self.row('C1', 0, 'EXIT'), self.row('C1', 0, 'OTHER'), self.row('C1', 9)]:
            with self.subTest(record=record):
                result = self.score([record], [self.truth('T', 0)])
                self.assertEqual((result['false_positive_count'], result['false_negative_count']), (1, 1))
                self.assertIsNone(result['targets'][0]['matched_truth_id'])
                self.assertIsNone(result['targets'][0]['class_correct'])

    def test_empty_predictions_keep_all_truth_as_missing(self):
        result = self.score([], [self.truth('T', 0)])
        self.assertEqual(result['missing_ids'], ['T'])
        self.assertEqual((result['precision'], result['recall'], result['f1']), (0, 0, 0))

    def test_wrong_class_cannot_take_nearer_other_class(self):
        truth = [self.truth('V', 0), self.truth('E', .01, 'EXIT')]
        result = self.score([self.row('C_EXIT_1', 0, 'EXIT')], truth, .02)
        self.assertEqual(self.mapping(result), {'C_EXIT_1': 'E'})
        self.assertEqual(result['missing_ids'], ['V'])

    def test_independent_rotation_translation_and_3d_gate(self):
        truth = [self.truth('T', 1, y=3, z=.4)]
        record = self.row('C_V_1', 1, y=0, z=.2)
        alignment = dict(x=1, y=2, z=.2, yaw=math.pi/2)
        self.assertTrue(score_targets([record], truth, alignment, .01)['all_required_targets_correct'])
        result = score_targets([record | {'z': .4}], truth, alignment, .1)
        self.assertEqual(result['correct_unique_targets'], 0)

    def test_gate_boundary_is_inclusive(self):
        self.assertEqual(self.score([self.row('C', .1)], [self.truth('T', 0)], .1)['correct_unique_targets'], 1)

    def test_all_six_with_extra_is_not_full_success(self):
        labels = ['VALVE', 'VALVE', 'EXIT', 'EXIT', 'ELECTRIC', 'ELECTRIC']
        truth = [self.truth('T'+str(i), i*2, label) for i, label in enumerate(labels)]
        records = [self.row('C'+str(5-i), i*2+.01, label) for i, label in enumerate(labels)]
        records.append(self.row('C_EXTRA', 99))
        result = self.score(records, truth)
        self.assertEqual(result['correct_unique_targets'], 6)
        self.assertEqual(result['false_positive_count'], 1)
        self.assertFalse(result['all_required_targets_correct'])

    def test_malformed_records_raise_instead_of_disappearing(self):
        for patch in [{'target_id': ''}, {'class_label': ''}, {'stamp': 0}, {'z': float('inf')}]:
            with self.subTest(patch=patch), self.assertRaises(ValueError):
                self.score([self.row('C', 0) | patch], [self.truth('T', 0)])

    def test_truth_checked_without_predictions(self):
        for truth in [[], [self.truth('T', 0)]*2, [self.truth('T', 0) | {'frame': 'map'}],
                      [self.truth('T', 0) | {'position': [0, float('nan'), 0]}],
                      [self.truth('T', 0) | {'position': [0, 0]}]]:
            with self.subTest(truth=truth), self.assertRaises(ValueError):
                self.score([], truth)

    def test_invalid_alignment_tolerance_and_matching_mode(self):
        truth, rows = [self.truth('T', 0)], [self.row('C', 0)]
        for tolerance in [0, -1, float('nan'), float('inf')]:
            with self.subTest(tolerance=tolerance), self.assertRaises(ValueError):
                self.score(rows, truth, tolerance)
        with self.assertRaises(ValueError):
            score_targets(rows, truth, self.alignment | {'yaw': float('nan')}, .1)
        with self.assertRaisesRegex(ValueError, 'unknown_matching_mode'):
            self.score(rows, truth, matching='automatic')

    def test_legacy_fixed_id_mode_is_available(self):
        truth = [self.truth('T', 0)]
        self.assertTrue(self.score([self.row('T', 0)], truth, matching='id')['all_required_targets_correct'])
        with self.assertRaisesRegex(ValueError, 'unknown_confirmed_target'):
            self.score([self.row('C', 0)], truth, matching='id')
        self.assertFalse(self.score([self.row('T', 0, 'EXIT')], truth, matching='id')['targets'][0]['class_correct'])

    def test_small_assignments_against_exhaustive_oracle(self):
        rng = random.Random(13)
        for _ in range(40):
            truth = [self.truth('T'+str(i), rng.uniform(-1, 1), rng.choice(['VALVE', 'EXIT'])) for i in range(3)]
            records = [self.row('C'+str(i), rng.uniform(-1, 1), rng.choice(['VALVE', 'EXIT'])) for i in range(4)]
            best = (0, 0.0)
            for choices in itertools.product(range(-1, len(truth)), repeat=len(records)):
                used = [j for j in choices if j >= 0]
                if len(set(used)) != len(used):
                    continue
                distances = []
                for row, j in zip(records, choices):
                    if j < 0:
                        continue
                    distance = abs(row['x']-truth[j]['position'][0])
                    if row['class_label'] != truth[j]['class'] or distance > .5:
                        break
                    distances.append(distance)
                else:
                    best = min(best, (-len(distances), sum(distances)))
            result = self.score(records, truth, .5)
            self.assertEqual(-result['correct_unique_targets'], best[0])
            self.assertAlmostEqual(sum(r['position_error_m'] or 0 for r in result['targets']), best[1])

    def test_default_cli_accepts_runtime_id_and_preserves_output(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as directory:
            d = Path(directory); row = self.row('C_VALVE_2', 1)
            with (d/'records.csv').open('w', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=list(row)); writer.writeheader(); writer.writerow(row)
            (d/'truth.json').write_text(json.dumps([self.truth('valve_truth', 1)]))
            (d/'alignment.json').write_text(json.dumps(self.alignment | {'method': 'independent_test_fixture'}))
            env = dict(os.environ, PYTHONPATH=str(root/'src/g13_localization'))
            command = [sys.executable, str(root/'scripts/evaluate_targets.py'), '--records', str(d/'records.csv'),
                       '--truth', str(d/'truth.json'), '--alignment', str(d/'alignment.json'),
                       '--tolerance', '.1', '--output', str(d/'score.json')]
            result = subprocess.run(command, env=env, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            score = json.loads((d/'score.json').read_text())
            self.assertTrue(score['all_required_targets_correct'])
            self.assertEqual(score['targets'][0]['matched_truth_id'], 'valve_truth')
            before = (d/'score.json').read_bytes()
            self.assertNotEqual(subprocess.run(command, env=env, capture_output=True).returncode, 0)
            self.assertEqual((d/'score.json').read_bytes(), before)


if __name__ == '__main__':
    unittest.main()
