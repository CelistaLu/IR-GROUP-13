import math
import unittest

from sign_motion import SignAttempts, aim_yaw, compensated_turn, relative_yaw, retry_yaw


class CameraAimingTests(unittest.TestCase):
    def test_spin_is_the_short_relative_angle_across_either_wrap(self):
        for a, b, result in ((-179, 179, 2), (179, -179, -2)):
            self.assertAlmostEqual(relative_yaw(math.radians(a), math.radians(b)),
                                   math.radians(result))

    def test_rotating_the_camera_offset_centers_the_target(self):
        pose, target = (1., 2., math.pi), (.15, 1.75, .4)
        yaw = aim_yaw(pose, target)
        co, si = math.cos(yaw), math.sin(yaw)
        cx, cy = pose[0] + .064 * co + .047 * si, pose[1] + .064 * si - .047 * co
        self.assertAlmostEqual(relative_yaw(math.atan2(target[1]-cy, target[0]-cx), yaw), 0.)
        self.assertIsNone(aim_yaw(pose, None))
        self.assertIsNone(aim_yaw(pose, (1.01, 2.)))

    def test_retry_checks_both_fields_and_camera_offset(self):
        pose, target = (0., 0., -.8), (1.5, 0., .4)
        yaw = retry_yaw(pose, target)
        self.assertAlmostEqual(relative_yaw(yaw, aim_yaw(pose, target)), math.radians(8.))
        self.assertIsNone(retry_yaw(pose, target, hfov_rad=math.radians(22.)))
        self.assertIsNone(retry_yaw(pose, target, vfov_rad=math.radians(24.)))
        self.assertIsNone(retry_yaw(pose, (.85, 0., .4)))
        self.assertIsNone(retry_yaw(pose, target, cam_x=1.3))

    def test_retry_always_turns_about_the_offset_from_the_current_heading(self):
        target = (1.5, 0., .4)
        aimed = aim_yaw((0., 0., 0.), target)
        for off in (-7.9, -4., -1., 0., 1., 4., 7., 7.9):
            with self.subTest(heading_error_deg=off):
                pose = (0., 0., aimed + math.radians(off))
                yaw = retry_yaw(pose, target)
                # 8 deg from the aimed heading, never nearly the current view.
                self.assertAlmostEqual(abs(math.degrees(relative_yaw(yaw, aimed))), 8.)
                self.assertGreaterEqual(abs(math.degrees(relative_yaw(yaw, pose[2]))), 7.5)
                if abs(off) > .5:
                    self.assertLess(relative_yaw(yaw, aimed) * relative_yaw(pose[2], aimed), 0.)


    def test_measured_overshoot_shortens_but_never_reverses_a_turn(self):
        five = math.radians(5.)
        # 11-29: commanded 19.9 / 14.7 / 10.6 deg ended 5.0-5.9 deg past the sign.
        for delta, command in ((19.9, 14.9), (-12.6, -7.6), (10., 5.), (8., 4.), (-2., -1.), (0., 0.)):
            with self.subTest(delta_deg=delta):
                self.assertAlmostEqual(math.degrees(compensated_turn(math.radians(delta), five)), command)
        self.assertAlmostEqual(compensated_turn(.3, 0.), .3)
        for bad in (-.1, math.nan):
            with self.assertRaises(ValueError):
                compensated_turn(.3, bad)

    def test_retry_fit_tolerates_the_stop_error_either_side(self):
        pose, target = (0., 0., 0.), (1.5, 0., .4)
        narrow = math.radians(40.)  # e.g. a narrower detector field: horizontal fit binds.
        self.assertIsNotNone(retry_yaw(pose, target, hfov_rad=narrow))
        self.assertIsNone(retry_yaw(pose, target, hfov_rad=narrow, fit_margin_rad=math.radians(5.)))
        # Default 60 deg camera: the margin keeps the same 8 deg heading.
        self.assertAlmostEqual(retry_yaw(pose, target, fit_margin_rad=math.radians(5.)), retry_yaw(pose, target))
        with self.assertRaises(ValueError):
            retry_yaw(pose, target, fit_margin_rad=-.1)

class PhysicalSignTests(unittest.TestCase):
    def setUp(self):
        self.ledger = SignAttempts()
        self.pose = (0., 1., 0.)
        self.sign = (1.5, 1., .4)

    def test_moving_and_elapsed_cooldown_are_both_required(self):
        entry = self.ledger.start("EXIT", self.sign, self.pose, 10.)
        self.ledger.fail(entry, self.pose, 20.)
        self.assertEqual(self.ledger.trigger_reason(entry, (.2, 1., 0.), 21.99), "sign_cooldown")
        self.assertEqual(self.ledger.trigger_reason(entry, (0., 1., math.pi), 22.), "insufficient_translation")
        self.assertEqual(self.ledger.trigger_reason(entry, (.199, 1., 0.), 22.), "insufficient_translation")
        self.assertIsNone(self.ledger.trigger_reason(entry, (.2, 1., 0.), 22.))

    def test_far_sign_waits_without_using_an_attempt(self):
        ledger = SignAttempts(max_range_m=2.5)
        far, near = (3.01, 1., .4), (2.5, 1., .4)
        self.assertEqual(ledger.trigger_reason(None, self.pose, 1., far), "sign_too_far")
        self.assertIsNone(ledger.trigger_reason(None, self.pose, 1., near))
        # Without a map position or a robot pose the gate cannot apply.
        self.assertIsNone(ledger.trigger_reason(None, self.pose, 1., None))
        self.assertIsNone(ledger.trigger_reason(None, None, 1., far))
        entry = ledger.start("ELECTRIC", near, self.pose, 1.)
        ledger.fail(entry, self.pose, 2.)
        self.assertEqual(ledger.trigger_reason(entry, (-.6, 1., 0.), 10., near), "sign_too_far")
        self.assertEqual(entry.attempts, 1)
        self.assertIsNone(ledger.trigger_reason(entry, (.3, 1., 0.), 10., near))
        # The default keeps the previous behaviour.
        self.assertIsNone(SignAttempts().trigger_reason(None, self.pose, 1., (50., 1., .4)))
        for bad in (0., -1., float("nan")):
            with self.assertRaises(ValueError):
                SignAttempts(max_range_m=bad)

    def test_far_attempts_have_their_own_budget(self):
        # D's runs 12-03: far confirmations used up a branch board's attempts,
        # yet a blocked board could only be confirmed from 3.9-4.8 m.
        ledger = SignAttempts(max_range_m=2.5, max_far_attempts=2)
        sign, far, near = (5., 1., .4), (0., 1., 0.), (3.5, 1., 0.)
        self.assertIsNone(ledger.trigger_reason(None, far, 1., sign))
        entry = ledger.start("ELECTRIC", sign, far, 1.)
        self.assertEqual((entry.far_attempts, entry.attempts, entry.last_far), (1, 0, True))
        self.assertTrue(ledger.can_attempt(entry, far))  # The 8 deg retry at this stop.
        ledger.fail(entry, far, 2.)
        ledger.start("ELECTRIC", sign, far, 3.)
        ledger.fail(entry, far, 4.)
        self.assertFalse(ledger.can_attempt(entry, far))
        self.assertTrue(ledger.can_attempt(entry))
        moved_far = (.3, 1., 0.)
        self.assertEqual(ledger.trigger_reason(entry, moved_far, 10., sign), "sign_too_far")
        # Nearer, the full near budget is still there.
        self.assertIsNone(ledger.trigger_reason(entry, near, 10., sign))
        for k in range(4):
            ledger.start("ELECTRIC", sign, near, 11. + k)
            self.assertFalse(entry.last_far)
            ledger.fail(entry, near, 11.5 + k)
        self.assertEqual((entry.far_attempts, entry.attempts), (2, 4))
        # Near attempts used up: the sign is given up, far or near.
        self.assertEqual(ledger.trigger_reason(entry, near, 30., sign), "sign_attempt_limit")
        self.assertEqual(ledger.trigger_reason(entry, moved_far, 30., sign), "sign_attempt_limit")
        self.assertIsNone(ledger.pending_revisit())

    def test_undo_and_range_crossing_use_the_right_budget(self):
        ledger = SignAttempts(max_range_m=2.5, max_far_attempts=1)
        sign, far, near = (5., 1., .4), (0., 1., 0.), (3.5, 1., 0.)
        entry = ledger.start("VALVE", sign, near, 1.)
        ledger.fail(entry, near, 2.)
        previous = (entry.position, entry.start_pose)
        ledger.start("VALVE", sign, far, 3.)
        self.assertEqual((entry.far_attempts, entry.attempts), (1, 1))
        ledger.undo_start(entry, previous)
        self.assertEqual((entry.far_attempts, entry.attempts), (0, 1))
        ledger.start("VALVE", sign, far, 4.)
        ledger.fail(entry, far, 5.)
        # Triggered near, stopped just beyond the range, no far attempt left:
        # counted as a near attempt instead of failing.
        beyond = (2.4, 1., 0.)
        ledger.start("VALVE", sign, beyond, 6.)
        self.assertEqual((entry.far_attempts, entry.attempts, entry.last_far), (1, 2, False))
        ledger.undo_start(entry, previous)
        self.assertEqual((entry.far_attempts, entry.attempts), (1, 1))
        for bad in (-1, 1.5, True):
            with self.assertRaises(ValueError):
                SignAttempts(max_far_attempts=bad)

    def test_steep_sighting_wants_a_revisit_without_an_attempt(self):
        seen_from = (1.4, 2.5, 0.)
        entry = self.ledger.defer("ELECTRIC", self.sign, seen_from)
        self.assertEqual((entry.attempts, entry.failed_at, entry.failed_pose), (0, None, seen_from))
        self.assertIsNone(self.ledger.trigger_reason(entry, self.pose, 1., self.sign))
        self.assertIs(self.ledger.defer("ELECTRIC", (1.6, 1., .4), (0., 0., 0.)), entry)
        self.assertEqual(entry.failed_pose, seen_from)  # The first steep view is kept.
        self.assertIs(self.ledger.next_revisit(), entry)
        self.assertIsNone(self.ledger.next_revisit())
        # A real failure replaces the stand-in pose.
        self.ledger.start("ELECTRIC", self.sign, self.pose, 5.)
        self.ledger.fail(entry, self.pose, 6.)
        self.assertEqual(entry.failed_pose, self.pose)
        self.assertIsNone(self.ledger.defer("ELECTRIC", None, self.pose))
        self.assertIsNone(self.ledger.defer("ELECTRIC", self.sign, None))
        exhausted = SignAttempts(max_attempts=1)
        spent = exhausted.start("VALVE", self.sign, self.pose, 1.)
        exhausted.defer("VALVE", self.sign, seen_from)
        self.assertIsNone(exhausted.pending_revisit())
        self.assertEqual(spent.attempts, 1)

    def test_same_class_slots_do_not_share_attempt_caps(self):
        for _ in range(4):
            entry = self.ledger.start("EXIT", self.sign, self.pose, 1.)
            self.ledger.fail(entry, self.pose, 2.)
        nearby = self.ledger.match("EXIT", (1.7, 1., .4))
        self.assertIs(nearby, entry)
        self.assertEqual(self.ledger.trigger_reason(nearby, (2., 2., 0.), 30.), "sign_attempt_limit")
        self.assertRaises(ValueError, self.ledger.start, "EXIT", self.sign, self.pose, 31.)
        other = self.ledger.start("EXIT", (2.01, 1., .4), self.pose, 31.)
        self.assertIsNot(other, entry)
        self.assertIsNone(self.ledger.match("ELECTRIC", self.sign))
        self.assertEqual(other.attempts, 1)

    def test_revisit_is_once_across_ordinary_retriggers(self):
        entry = self.ledger.start("EXIT", self.sign, self.pose, 1.)
        self.ledger.fail(entry, (.1, 1., 0.), 2.)
        self.assertIs(self.ledger.pending_revisit(), entry)
        self.assertIs(self.ledger.next_revisit(), entry)
        self.assertIsNone(self.ledger.next_revisit())
        self.ledger.start("EXIT", self.sign, (2., 2., 1.), 40.)
        self.ledger.fail(entry, (2., 2., 1.), 50.)
        self.assertIsNone(self.ledger.next_revisit())
        self.ledger.registered(entry)
        self.assertIsNone(self.ledger.match("EXIT", self.sign))

    def test_missing_map_position_only_uses_trusted_id(self):
        entry = self.ledger.start("EXIT", None, self.pose, 1., "sign_exit")
        self.ledger.fail(entry, self.pose, 2.)
        self.assertIsNone(self.ledger.pending_revisit())
        self.assertIs(self.ledger.match("EXIT", self.sign, "sign_exit"), entry)
        self.assertIsNone(self.ledger.match("EXIT", None, "other"))
        self.assertIsNone(self.ledger.match("EXIT", None))

    def test_cap_prevents_active_revisit(self):
        ledger = SignAttempts(max_attempts=1)
        entry = ledger.start("A", self.sign, self.pose, 10.)
        ledger.fail(entry, self.pose, 12.)
        self.assertIsNone(ledger.next_revisit())
