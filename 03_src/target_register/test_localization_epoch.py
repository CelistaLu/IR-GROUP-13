"""The map-frame provenance follows the record; the accepted evidence stays immutable."""
import csv
import json
from pathlib import Path
import tempfile
import unittest

from target_register import Confirmation, TargetRegister


class RegisterEpochTests(unittest.TestCase):
    def test_two_jumps_annotate_only_earlier_records_and_preserve_accepted_coordinates(self):
        register = TargetRegister(["a", "b", "c"], min_valid_detections=1)
        for epoch, key in enumerate(("a", "b", "c")):
            if epoch:
                register.note_localization_jump()
            self.assertTrue(register.register(Confirmation(
                key, 1, True, "map", 2. + epoch, -4., 10. + epoch, "EXIT", .3, key + ".png")).accepted)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            register.save_json(path / "targets.json")
            register.save_csv(path / "targets.csv")
            payload = json.loads((path / "targets.json").read_text())
            self.assertTrue(payload["runtime_complete"])
            self.assertEqual([(r["localization_epoch"], r["jumps_since_registration"], r["x"], r["y"])
                              for r in payload["records"]],
                             [(0, 2, 2., -4.), (1, 1, 3., -4.), (2, 0, 4., -4.)])
            with (path / "targets.csv").open(newline="") as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual([(r["target_id"], float(r["x"]), float(r["y"])) for r in rows],
                             [("a", 2., -4.), ("b", 3., -4.), ("c", 4., -4.)])
