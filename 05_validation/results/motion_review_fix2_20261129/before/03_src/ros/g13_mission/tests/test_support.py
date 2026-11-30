from dataclasses import replace
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from g13_mission.support import Association, ConfirmationEvidence, HealthMonitor, Observation, StopDetector


def observation(t=1., **kwargs):
    return replace(Observation(int(t*1e9), t, "sign_exit", "EXIT", True, (1., 2., .5), f"{t}.png"), **kwargs)


class AssociationTests(unittest.TestCase):
    def test_trust_inventory_id(self):
        a = Association({"sign_exit": "EXIT"})
        self.assertEqual(a.associate(observation()), "sign_exit")

    def test_wrong_id_class_pair_rejected(self):
        a = Association({"sign_exit": "EXIT", "v": "VALVE"})
        self.assertIsNone(a.associate(observation(class_label="VALVE")))

    def test_invalid_raises_trusted_candidate_but_no_position_used(self):
        a = Association({"sign_exit": "EXIT"})
        obs = observation(valid=False, position=None)
        self.assertEqual(a.associate(obs), "sign_exit")
        self.assertFalse(obs.usable())

    def test_duplicate_and_old_images_rejected(self):
        a = Association({"sign_exit": "EXIT"})
        a.associate(observation(2.))
        self.assertIsNone(a.associate(observation(2.)))
        self.assertIsNone(a.associate(observation(1.)))

    def test_position_does_not_use_inventory_identity(self):
        a = Association({"truth_id_A": "VALVE", "truth_id_B": "VALVE"}, "class_position")
        first = observation(class_label="VALVE", target_id="wrong_visual_id")
        self.assertEqual(a.associate(first), "C_VALVE_1")
        self.assertEqual(a.associate(replace(first, stamp_ns=2_000_000_000, position=(1.2, 2., .5))), "C_VALVE_1")
        self.assertEqual(a.associate(replace(first, stamp_ns=3_000_000_000, position=(3., 2., .5))), "C_VALVE_2")
        self.assertEqual(a.required, {"C_VALVE_1": "VALVE", "C_VALVE_2": "VALVE"})

    def test_position_invalid_cannot_create_cluster(self):
        a = Association({"a": "EXIT"}, "class_position")
        self.assertIsNone(a.associate(observation(valid=False, position=None)))
        self.assertFalse(a.holds)
        self.assertFalse(a.instances)

    def test_same_position_different_classes_are_distinct(self):
        a = Association({"a": "EXIT", "b": "VALVE"}, "class_position")
        self.assertEqual(a.associate(observation()), "C_EXIT_1")
        self.assertEqual(a.associate(observation(class_label="VALVE")), "C_VALVE_1")

    def test_quota_counts_confirmed_and_currently_held_signs(self):
        a = Association({"a": "EXIT"}, "class_position", hold_s=2.)
        a.associate(observation())
        self.assertIsNone(a.associate(observation(1.5, position=(5., 2., .5))))  # Still held.
        self.assertEqual(a.last_reason, "class_quota_reached")
        a.mark_registered("C_EXIT_1", (1., 2., .5))
        self.assertIsNone(a.associate(observation(9., position=(5., 2., .5))))  # Confirmed.
        self.assertEqual(a.last_reason, "class_quota_reached")

    def test_ambiguous_cluster_is_not_arbitrarily_matched(self):
        a = Association({"a": "EXIT", "b": "EXIT"}, "class_position")
        a.associate(observation(position=(0., 0., 0.)))
        a.associate(observation(1.1, position=(.8, 0., 0.)))
        self.assertIsNone(a.associate(observation(1.2, position=(.4, 0., 0.))))
        self.assertEqual(a.last_reason, "ambiguous_cluster")
        a.mark_registered("C_EXIT_1", (0., 0., 0.))
        a.mark_registered("C_EXIT_2", (.8, 0., 0.))
        self.assertIsNone(a.associate(observation(20., position=(.4, 0., 0.))))
        self.assertEqual(a.last_reason, "ambiguous_cluster")

    def test_noisy_first_sighting_does_not_consume_a_slot(self):
        # Old behaviour: the noisy far estimate became a permanent anchor, the
        # accurate close view became VALVE_2, and the second board was refused.
        a = Association({"truth_a": "VALVE", "truth_b": "VALVE"}, "class_position", hold_s=2.)
        self.assertEqual(a.associate(observation(1., class_label="VALVE", position=(0., 0., .5))), "C_VALVE_1")
        self.assertEqual(a.associate(observation(4., class_label="VALVE", position=(.6, 0., .5))), "C_VALVE_1")
        a.mark_registered("C_VALVE_1", (.6, 0., .5))
        self.assertEqual(a.associate(observation(6., class_label="VALVE", position=(.6, 3.5, .5))), "C_VALVE_2")
        a.mark_registered("C_VALVE_2", (.6, 3.5, .5))
        self.assertEqual(a.associate(observation(8., class_label="VALVE", position=(.7, 0., .5))), "C_VALVE_1")
        self.assertEqual(a.registered, {"C_VALVE_1", "C_VALVE_2"})

    def test_busy_slot_keeps_its_sign_and_other_sign_gets_next_slot(self):
        a = Association({"truth_a": "VALVE", "truth_b": "VALVE"}, "class_position", hold_s=2.)
        busy = lambda slot: slot == "C_VALVE_1"  # e.g. cooling down after a failed attempt
        self.assertEqual(a.associate(observation(1., class_label="VALVE", position=(0., 0., .5)), busy), "C_VALVE_1")
        self.assertEqual(a.associate(observation(30., class_label="VALVE", position=(.1, 0., .5)), busy), "C_VALVE_1")
        self.assertEqual(a.associate(observation(31., class_label="VALVE", position=(0., 3.5, .5)), busy), "C_VALVE_2")

    def test_hold_is_released_when_core_is_done_and_sign_unseen(self):
        a = Association({"truth_a": "VALVE", "truth_b": "VALVE"}, "class_position", hold_s=2.)
        a.associate(observation(1., class_label="VALVE", position=(0., 0., .5)))
        self.assertIn("C_VALVE_1", a.holds)
        self.assertEqual(a.associate(observation(5., class_label="VALVE", position=(0., 3.5, .5))), "C_VALVE_1")
        self.assertEqual(set(a.holds), {"C_VALVE_1"})

    def test_unconfirmed_anchor_follows_latest_sighting(self):
        a = Association({"truth_a": "VALVE", "truth_b": "VALVE"}, "class_position", hold_s=2.)
        for i, x in enumerate((0., .4, .8, 1.2)):
            self.assertEqual(a.associate(observation(1.+i*.5, class_label="VALVE", position=(x, 0., .5))), "C_VALVE_1")
        self.assertEqual(a.holds["C_VALVE_1"][1], (1.2, 0., .5))

    def test_class_position_registration_requires_position(self):
        a = Association({"a": "EXIT"}, "class_position")
        with self.assertRaises(ValueError):
            a.mark_registered("C_EXIT_1")
        t = Association({"sign_exit": "EXIT"})
        t.mark_registered("sign_exit")
        self.assertEqual(t.registered, {"sign_exit"})
        self.assertFalse(t.instances)


class EvidenceTests(unittest.TestCase):
    def make(self):
        return ConfirmationEvidence("sign_exit", "EXIT", 1., 10.)

    def test_three_distinct_frames_mean_and_references(self):
        c = self.make()
        for i in range(3):
            self.assertTrue(c.add("sign_exit", observation(i+2., position=(1.+i*.1, 2., .5)), i+2.))
        r = c.result()
        self.assertAlmostEqual(r["position"][0], 1.1)
        self.assertEqual(r["count"], 3)
        self.assertEqual(len(r["image_refs"]), 3)

    def test_duplicate_does_not_accumulate(self):
        c = self.make()
        for _ in range(4):
            c.add("sign_exit", observation(2.), 2.)
        self.assertIsNone(c.result())
        self.assertEqual(len(c.observations), 1)

    def test_invalid_pose_does_not_count(self):
        for changes in ({"valid": False, "position": None}, {"position": (float("nan"), 0., 0.)},
                        {"frame_id": "odom"}, {"image_ref": ""}, {"class_label": "VALVE"}):
            with self.subTest(changes=changes):
                self.assertFalse(self.make().add("sign_exit", observation(2., **changes), 2.))

    def test_deadline_and_pre_confirmation_images_rejected(self):
        c = self.make()
        self.assertFalse(c.add("sign_exit", observation(.5), 2.))
        self.assertFalse(c.add("sign_exit", observation(10.), 10.))
        self.assertFalse(c.add("sign_exit", observation(4.), 3.))

    def test_large_spread_fails_without_cherry_picking(self):
        c = self.make()
        for i, x in enumerate([1., 1., 1.5, 1., 1.]):
            c.add("sign_exit", observation(i+2., position=(x, 2., .5)), i+2.)
        self.assertIsNone(c.result())

    def test_new_attempt_does_not_inherit_old_evidence(self):
        c = self.make()
        c.add("sign_exit", observation(2.), 2.)
        self.assertFalse(self.make().observations)


class HealthTests(unittest.TestCase):
    def test_missing_and_stale(self):
        h = HealthMonitor({"camera": 2.})
        self.assertEqual(h.reasons(1.), ["camera:missing"])
        h.observe("camera", 1., 1.)
        self.assertFalse(h.reasons(2.))
        self.assertTrue(h.reasons(3.1))

    def test_repeated_old_stamp_does_not_refresh(self):
        h = HealthMonitor({"odom": 1.})
        h.observe("odom", 1., 1.)
        h.observe("odom", 1., 2.)
        self.assertTrue(h.reasons(2.1))

    def test_paused_sim_clock_does_not_age(self):
        h = HealthMonitor({"scan": 2.})
        h.observe("scan", 10., 10.)
        for _ in range(100):
            self.assertFalse(h.reasons(10.))

    def test_future_stamp_and_wheel_error(self):
        h = HealthMonitor({"tf": 2.})
        h.observe("tf", 4., 1.)
        self.assertTrue(h.reasons(1.))
        h.odometry_error = True
        self.assertIn("wheel_odometry:ERROR", h.reasons(4.))


class StopTests(unittest.TestCase):
    def feed(self, detector, start=1., end=2.1):
        for i in range(round((end-start)*10)+1):
            t = round(start + i*.1, 5)
            detector.observe(t, t, 0., 0.)

    def test_missing_odometry_never_stopped(self):
        self.assertFalse(StopDetector().stopped(100.))

    def test_dwell_and_freshness(self):
        d = StopDetector()
        self.feed(d)
        self.assertTrue(d.stopped(2.1))
        self.assertFalse(d.stopped(3.2))

    def test_moving_sample_resets_dwell(self):
        d = StopDetector()
        self.feed(d, 1., 1.8)
        d.observe(1.9, 1.9, .03, 0.)
        self.feed(d, 2., 2.5)
        self.assertFalse(d.stopped(2.5))

    def test_gap_does_not_prove_continuous_stop(self):
        d = StopDetector()
        d.observe(1., 1., 0., 0.)
        d.observe(2., 2., 0., 0.)
        self.assertFalse(d.stopped(2.))

    def test_old_zeros_and_duplicate_stamps_do_not_count(self):
        d = StopDetector()
        d.reset(5.)
        self.feed(d)
        self.assertFalse(d.stopped(5.))
        for t in range(6, 10):
            d.observe(5., t, 0., 0.)
        self.assertFalse(d.stopped(9.))

    def test_threshold_boundary_and_nan_rejected(self):
        for linear, angular in [(.02, 0.), (0., .05), (float("nan"), 0.)]:
            d = StopDetector()
            for i in range(15):
                t = 1.+i*.1
                d.observe(t, t, linear, angular)
            self.assertFalse(d.stopped(t))


if __name__ == "__main__":
    unittest.main()
