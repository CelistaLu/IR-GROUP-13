import math
import unittest

from g13_mission.slam_jump import JumpDetector, JumpSettings, SE2


class JumpDetectorTests(unittest.TestCase):
    def test_slow_accumulated_yaw_and_wraparound(self):
        monitor = JumpDetector()
        for tick in range(3001):
            angle = math.radians(170 + 25*tick/3000)
            sample = SE2(0., 0., math.atan2(math.sin(angle), math.cos(angle)))
            self.assertIsNone(monitor.update(tick/5, sample))
        self.assertEqual(monitor.jumps, [])

    def test_short_window_translation_below_threshold_and_old_samples(self):
        monitor = JumpDetector()
        for tick in range(31):
            self.assertIsNone(monitor.update(tick/5, SE2(.29*tick/10, 0., 0.)))

    def test_thresholds_include_equality(self):
        for sample in (SE2(.3, .4, 0.), SE2(0., 0., math.radians(-5))):
            with self.subTest(sample=sample):
                monitor = JumpDetector()
                monitor.update(0., SE2(0., 0., 0.))
                self.assertEqual(monitor.update(2., sample), "started")
                self.assertEqual(monitor.active.started_at, 2.)

    def test_single_event_even_when_jump_keeps_moving(self):
        monitor = JumpDetector()
        for t, x, expected in [(0., 0., None), (.2, 1., "started"), (.4, 1.7, None),
                               (1., 1.8, None), (2., 1.81, None), (3., 1.81, None),
                               (4., 1.81, "settled"), (4.2, 1.81, None)]:
            self.assertEqual(monitor.update(t, SE2(x, 0., 0.)), expected)
        event, = monitor.jumps
        self.assertIsNone(monitor.active)
        self.assertEqual(event.before, SE2(0., 0., 0.))
        self.assertEqual(event.settled_at, 4.)
        self.assertAlmostEqual(event.as_dict()["translation_m"], 1.81)
        self.assertFalse(event.timed_out)

    def test_settlement_requires_whole_window_within_tolerance(self):
        monitor = JumpDetector()
        monitor.update(0., SE2(0., 0., 0.))
        monitor.update(.2, SE2(1., 0., 0.))
        for t, x in [(1., .96), (2., 1.04), (3., 1.), (3.2, 1.), (4., 1.)]:
            self.assertIsNone(monitor.update(t, SE2(x, 0., 0.)))
        self.assertEqual(monitor.update(5., SE2(1., 0., 0.)), "settled")

    def test_timeout_uses_latest_valid_transform(self):
        monitor = JumpDetector(JumpSettings(settle_timeout_s=4.))
        monitor.update(0., SE2(0., 0., 0.))
        monitor.update(1., SE2(1., 0., 0.))
        for t in (2., 3., 4.):
            self.assertIsNone(monitor.update(t, SE2(t, 0., 0.)))
        self.assertIsNone(monitor.update(5., None))
        self.assertEqual(monitor.update(5.2, SE2(5.2, 0., 0.)), "settled")
        self.assertTrue(monitor.jumps[0].timed_out)
        self.assertAlmostEqual(monitor.jumps[0].after.x, 5.2)

    def test_unavailable_tf_does_not_bridge_an_outage_or_satisfy_dwell(self):
        monitor = JumpDetector()
        monitor.update(0., SE2(0., 0., 0.))
        self.assertIsNone(monitor.update(.2, None))
        self.assertIsNone(monitor.update(.4, SE2(4., 0., 0.)))
        self.assertEqual(monitor.update(.6, SE2(5., 0., 0.)), "started")
        monitor.update(2., None)
        for t in (2.2, 3.6, 4.4):
            self.assertIsNone(monitor.update(t, SE2(5., 0., 0.)))
        self.assertEqual(monitor.update(5.2, SE2(5., 0., 0.)), "settled")

    def test_map_frame_change_rotates_xy_and_heading_preserves_height(self):
        old = SE2(1., -2., math.pi/2)
        new = SE2(-3., 4., -math.pi/4)
        delta = new.compose(old.inverse())
        for transform, value in ((SE2.position, (2., -1., .75)), (SE2.pose, (2., -1., .2))):
            reexpressed = transform(delta, transform(old, value))
            for actual, expected in zip(reexpressed, transform(new, value)):
                self.assertAlmostEqual(actual, expected)
