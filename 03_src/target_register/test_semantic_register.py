import csv
from dataclasses import replace
from pathlib import Path
import tempfile
import unittest
from target_register import TargetRegister, Confirmation


class SemanticTests(unittest.TestCase):
    def setUp(self):
        self.register = TargetRegister(["sign_exit"], min_valid_detections=3, required_classes={"sign_exit": "EXIT"})
        self.evidence = Confirmation("sign_exit", 3, True, "map", 1., 2., 12.5, "EXIT", .4, "last.png", ("a.png", "b.png", "last.png"))

    def test_csv_exact_contract_and_confirmation_time(self):
        self.assertTrue(self.register.register(self.evidence).accepted)
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/"targets.csv"
            self.register.save_csv(path)
            with path.open(newline="") as stream:
                rows = list(csv.reader(stream))
        self.assertEqual(rows[0], ["target_id", "class_label", "stamp", "x", "y", "z", "frame_id", "image_ref"])
        self.assertEqual(rows[1], ["sign_exit", "EXIT", "12.5", "1.0", "2.0", "0.4", "map", "last.png"])

    def test_bad_z_class_reference_rejected(self):
        for changes in ({"z": float("nan")}, {"class_label": "VALVE"}, {"image_ref": ""}, {"class_label": ""}):
            self.assertFalse(self.register.register(replace(self.evidence, **changes)).accepted)
        self.assertFalse(self.register.complete)

    def test_string_duplicate_preserves_original(self):
        self.register.register(self.evidence)
        self.assertFalse(self.register.register(replace(self.evidence, x=50.)).accepted)
        self.assertEqual(self.register.records[0].image_refs, self.evidence.image_refs)
        self.assertEqual(self.register.records[0].x, 1.)

    def test_generated_id_is_exported_verbatim(self):
        register = TargetRegister(["VALVE_1"], min_valid_detections=3)
        register.register(replace(self.evidence, target_id="VALVE_1", class_label="VALVE"))
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/"targets.csv"
            register.save_csv(path)
            self.assertIn("VALVE_1,VALVE,", path.read_text())

    def test_empty_csv_still_has_header(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/"targets.csv"
            self.register.save_csv(path)
            self.assertEqual(len(path.read_text().splitlines()), 1)

    def test_mixed_ids_keep_legacy_numeric_order(self):
        register = TargetRegister([3, "sign_exit", 12], min_valid_detections=3)
        self.assertEqual(register.missing_ids, (3, 12, "sign_exit"))

    def test_string_configuration_rejects_blank(self):
        with self.assertRaises(ValueError):
            TargetRegister([" "], min_valid_detections=3)
