from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest

from target_register import Confirmation, TargetRegister


class TargetRegisterTests(unittest.TestCase):
    def setUp(self):
        self.register = TargetRegister([3, 7, 12], min_valid_detections=3)
        self.evidence = Confirmation(7, 3, True, "map", 4.2, 1.8, 10.0)

    def test_initial_state(self):
        self.assertEqual(self.register.missing_ids, (3, 7, 12))
        self.assertFalse(self.register.complete)

    def test_valid_record(self):
        self.assertTrue(self.register.register(self.evidence).accepted)
        self.assertEqual(self.register.records[0].x, 4.2)
        self.assertEqual(self.register.missing_ids, (3, 12))

    def test_invalid_evidence_never_changes_progress(self):
        cases = [
            ({"target_id": 99}, "unexpected_id"),
            ({"target_id": 7.0}, "unexpected_id"),
            ({"valid_detection_count": 2}, "insufficient_detections"),
            ({"valid_detection_count": -1}, "invalid_detection_count"),
            ({"valid_detection_count": True}, "invalid_detection_count"),
            ({"transform_valid": False}, "invalid_transform"),
            ({"frame_id": "camera"}, "invalid_frame"),
            ({"x": float("nan")}, "invalid_position"),
            ({"y": float("inf")}, "invalid_position"),
            ({"confirmed_at": -1}, "invalid_time"),
            ({"confirmed_at": float("nan")}, "invalid_time"),
        ]
        for changes, reason in cases:
            with self.subTest(changes=changes):
                result = self.register.register(replace(self.evidence, **changes))
                self.assertFalse(result.accepted)
                self.assertEqual(result.reason, reason)
                self.assertEqual(self.register.records, ())

    def test_duplicate_preserves_first_position_and_time(self):
        self.register.register(self.evidence)
        result = self.register.register(replace(self.evidence, x=99, confirmed_at=20))
        self.assertEqual(result.reason, "already_registered")
        self.assertEqual(len(self.register.records), 1)
        self.assertEqual(self.register.records[0].x, 4.2)
        self.assertEqual(self.register.records[0].first_confirmed_at, 10.0)

    def test_repeated_insufficient_summaries_do_not_accumulate(self):
        for _ in range(5):
            self.register.register(replace(self.evidence, valid_detection_count=1))
        self.assertEqual(self.register.records, ())

    def test_failed_confirmation_can_later_succeed(self):
        self.register.register(replace(self.evidence, transform_valid=False))
        self.assertTrue(self.register.register(self.evidence).accepted)

    def test_completion_requires_every_required_id(self):
        for target_id in (7, 3):
            self.register.register(replace(self.evidence, target_id=target_id))
            self.assertFalse(self.register.complete)
        self.register.register(replace(self.evidence, target_id=12))
        self.assertTrue(self.register.complete)
        self.assertEqual(self.register.missing_ids, ())

    def test_invalid_configuration(self):
        for ids, threshold in [([], 3), ([7, 7], 3), ([-1], 3), ([True], 3), ([7], 0), ([7], 1.5)]:
            with self.subTest(ids=ids, threshold=threshold):
                with self.assertRaises(ValueError):
                    TargetRegister(ids, min_valid_detections=threshold)

    def test_json_snapshot(self):
        self.register.register(self.evidence)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "records.json"
            self.register.save_json(path)
            result = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual(result["missing_ids"], [3, 12])
        self.assertFalse(result["runtime_complete"])
        self.assertEqual(result["records"][0]["target_id"], 7)


if __name__ == "__main__":
    unittest.main()
