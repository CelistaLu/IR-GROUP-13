import math
import unittest

from g13_mission.slam_jump import SE2
from g13_mission.support import Association, Observation


def sighting(label, position, at):
    return Observation(round(at * 1e9), at, "", label, True, position, f"{at}.png")


class AssociationRebaseTests(unittest.TestCase):
    def test_provisional_anchor_survives_expired_hold_and_rebase_until_near_registration(self):
        association = Association({"v": "VALVE", "w": "VALVE"}, "class_position")
        position = (1., 0., .3)
        first = association.associate(sighting("VALVE", position, 1.))
        association.mark_provisional(first, position)
        self.assertFalse(association.registered)
        self.assertFalse(association.instances)
        self.assertNotIn(first, association.holds)
        association.rebase_positions(SE2(3., -2., 0.).position)
        other = association.associate(sighting("VALVE", (1., 0., .3), 100.))
        self.assertNotEqual(first, other)
        near = (4.1, -2., .3)
        self.assertEqual(association.claim_revisit("VALVE", near, None, 101., lambda key: False), first)
        self.assertEqual(association.associate(sighting("VALVE", near, 102.)), first)
        association.mark_registered(first, near)
        self.assertEqual(association.instances[first], ("VALVE", near))
        self.assertFalse(association.provisional)

    def test_confirmed_and_held_positions_move_without_changing_slot_history(self):
        association = Association({"v": "VALVE", "e": "EXIT"}, "class_position")
        valve = association.associate(sighting("VALVE", (1., 0., .3), 1.))
        association.mark_registered(valve, (1., 0., .3))
        exit_slot = association.associate(sighting("EXIT", (0., 2., .4), 2.))
        stamps = association.last_stamps.copy()
        until = association.holds[exit_slot][2]
        association.rebase_positions(SE2(3., -2., math.pi / 2).position)

        self.assertEqual(association.instances[valve], ("VALVE", (3., -1., .3)))
        label, position, expires = association.holds[exit_slot]
        self.assertEqual((label, expires), ("EXIT", until))
        self.assertAlmostEqual(position[0], 1.)
        self.assertAlmostEqual(position[1], -2.)
        self.assertEqual(position[2], .4)
        self.assertEqual(association.last_stamps, stamps)
        self.assertEqual(association.registered, {valve})

    def test_loop_sign_geometry_if_the_correction_persists(self):
        # Old anchors and second EXIT from the pilot. The repeated VALVE sighting
        # in this control is constructed near the rebased anchor, with no later drift.
        association = Association({"v": "VALVE", "w": "VALVE", "a": "EXIT", "b": "EXIT"},
                                  "class_position")
        association.mark_registered("C_VALVE_1", (4.125, 1.572, .328))
        association.mark_registered("C_EXIT_1", (-1.404, -.005, .326))
        before = SE2(-.133, .102, -.119)
        after = SE2(-.075, 2.638, -.172)
        association.rebase_positions(after.compose(before.inverse()).position)
        self.assertEqual(association.associate(sighting("VALVE", (4.22, 3.91, .328), 300.)),
                         "C_VALVE_1")
        self.assertEqual(association.associate(sighting("EXIT", (.429, -1.047, .326), 301.)),
                         "C_EXIT_2")

    def test_two_recorded_corrections_leave_valve_outside_association_radius(self):
        association = Association({"v": "VALVE", "w": "VALVE"}, "class_position")
        association.mark_registered("C_VALVE_1", (4.125, 1.572, .328))
        transforms = [(SE2(-.123, .102, -.119), SE2(-.075, 2.638, -.172)),
                      (SE2(.224, 2.551, -.249), SE2(.040, 1.319, -.160))]
        for before, after in transforms:
            association.rebase_positions(after.compose(before.inverse()).position)
        distance = math.dist(association.instances["C_VALVE_1"][1], (4.138, 2.130, .327))
        self.assertAlmostEqual(distance, .894, delta=.005)
        self.assertEqual(association.associate(sighting("VALVE", (4.138, 2.130, .327), 527.6)),
                         "C_VALVE_2")
