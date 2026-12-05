"""Regression checks for IPPE selection. Source ROS and g13_interfaces first."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from sign_detection_node import BOARD, MAX_RMS_PX, unique_pose


class SignPoseTest(unittest.TestCase):
    def setUp(self):
        self.camera_matrix = np.array([[277.0, 0.0, 160.0],
                                       [0.0, 277.0, 120.0],
                                       [0.0, 0.0, 1.0]])
        self.info = SimpleNamespace(k=self.camera_matrix.ravel(), d=[])
        self.rotation = np.array([0.0, np.deg2rad(3.0), 0.0])
        self.centre = np.array([0.04, -0.05, 2.0])

    def detection_at(self, centre):
        pixels, _ = cv2.projectPoints(BOARD, self.rotation, centre, self.camera_matrix, None)
        return {'corners_tl_tr_br_bl': pixels.reshape(4, 2)}

    def test_near_frontal_ippe_preserves_centre_in_continuous_mode(self):
        for depth in (1.4, 2.0, 3.0):
            with self.subTest(depth=depth):
                centre = np.array([0.04, -0.05, depth])
                detection = self.detection_at(centre)
                self.assertIsNone(unique_pose(detection, self.info, allow_ambiguous_orientation=False))
                _, translation, error = unique_pose(detection, self.info)
                np.testing.assert_allclose(translation.ravel(), centre, atol=1e-5)
                self.assertLess(error, MAX_RMS_PX)

    def test_selects_lower_error_of_two_close_centres(self):
        slightly_farther = self.centre + [0.0, 0.0, 0.01]
        with patch('sign_detection_node.cv2.solvePnPGeneric', return_value=(
            2, (self.rotation, self.rotation), (slightly_farther, self.centre), None
        )):
            _, translation, _ = unique_pose(self.detection_at(self.centre), self.info)
        np.testing.assert_array_equal(translation, self.centre)

    def test_rejects_two_qualifying_but_distinct_centres(self):
        farther = self.centre + [0.0, 0.0, 0.03]
        detection = self.detection_at(self.centre)
        for candidate in (self.centre, farther):
            with patch('sign_detection_node.cv2.solvePnPGeneric', return_value=(
                1, (self.rotation,), (candidate,), None
            )):
                self.assertIsNotNone(unique_pose(detection, self.info))
        with patch('sign_detection_node.cv2.solvePnPGeneric', return_value=(
            2, (self.rotation, self.rotation), (self.centre, farther), None
        )):
            self.assertIsNone(unique_pose(detection, self.info))

    def test_single_qualifying_solution_survives(self):
        detection = self.detection_at(self.centre)
        for rejected in (self.centre + [0.03, 0.0, 0.0], self.centre * -1):
            with self.subTest(rejected=rejected), patch(
                'sign_detection_node.cv2.solvePnPGeneric', return_value=(
                    2, (self.rotation, self.rotation), (rejected, self.centre), None
                )
            ):
                _, translation, _ = unique_pose(detection, self.info, allow_ambiguous_orientation=False)
                np.testing.assert_array_equal(translation, self.centre)
