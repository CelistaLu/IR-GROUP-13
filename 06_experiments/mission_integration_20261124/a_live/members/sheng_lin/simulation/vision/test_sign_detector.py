"""Development regression checks, not an independent accuracy evaluation."""
from pathlib import Path
import unittest
import cv2
import numpy as np
from sign_detector import SignDetector, LABELS

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = {'exit00': 'EXIT', 'exit01': 'EXIT', 'camera_fixed': 'VALVE',
            'electric05': 'ELECTRIC', 'electric04_centered': 'ELECTRIC'}
COLORS = {'EXIT': (0, 170, 0), 'VALVE': (190, 40, 0), 'ELECTRIC': (0, 200, 230)}

def render(detector, color, artwork=None, erase=None, text=None):
    board = np.full((128, 192, 3), COLORS[color], np.uint8)
    if artwork:
        foreground = detector.templates[artwork].copy()
        if text:
            foreground[102:] = detector.templates[text][102:]
        if erase == 'text':
            foreground[102:] = False
        if erase == 'icon':
            foreground[:102] = False
        board[foreground] = (0, 0, 0) if color == 'ELECTRIC' else (255, 255, 255)
    image = np.full((240, 320, 3), 100, np.uint8)
    image[55:183, 65:257] = board
    return image

class DetectorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.detector = SignDetector()

    def accepted(self, image):
        return [r for r in self.detector.detect(image) if r['valid']]

    def test_real_development_positives(self):
        for name, label in FIXTURES.items():
            with self.subTest(name=name):
                image = cv2.imread(str(ROOT / 'validation/blocked/2026-11-16' / (name + '.png')))
                results = self.accepted(image)
                self.assertEqual([r['class_label'] for r in results], [label])
                corners = np.array(results[0]['corners_tl_tr_br_bl'])
                self.assertEqual(len(np.unique(corners, axis=0)), 4)

    def test_occluded_target_negative(self):
        image = cv2.imread(str(ROOT / 'validation/blocked/2026-11-16/north_front.png'))
        self.assertEqual(self.accepted(image), [])

    def test_clipped_real_board(self):
        image = cv2.imread(str(ROOT / 'validation/blocked/2026-11-16/electric04.png'))
        results = self.detector.detect(image)
        self.assertFalse(any(r['valid'] for r in results))
        self.assertIn('clipped_at_image_border', [r['reason'] for r in results])

    def test_color_alone_is_insufficient(self):
        for label in LABELS:
            with self.subTest(label=label):
                self.assertEqual(self.accepted(render(self.detector, label)), [])

    def test_missing_text_or_icon_rejected(self):
        for label in LABELS:
            for part in ('icon', 'text'):
                with self.subTest(label=label, missing=part):
                    self.assertEqual(self.accepted(render(self.detector, label, label, erase=part)), [])

    def test_color_artwork_disagreement(self):
        for color in LABELS:
            for artwork in LABELS:
                if color != artwork:
                    with self.subTest(color=color, artwork=artwork):
                        self.assertEqual(self.accepted(render(self.detector, color, artwork)), [])

    def test_mixed_icon_and_text(self):
        for label in LABELS:
            other = LABELS[(LABELS.index(label) + 1) % len(LABELS)]
            with self.subTest(label=label, text=other):
                self.assertEqual(self.accepted(render(self.detector, label, label, text=other)), [])

    def test_perspective_and_brightness(self):
        source = np.float32([[65,55],[256,55],[256,182],[65,182]])
        destination = np.float32([[78,64],[240,48],[249,174],[67,187]])
        transform = cv2.getPerspectiveTransform(source, destination)
        for label in LABELS:
            for brightness in (.5, 1.0):
                with self.subTest(label=label, brightness=brightness):
                    image = render(self.detector, label, label)
                    image = cv2.warpPerspective(image, transform, (320,240), borderValue=(100,100,100))
                    image = np.rint(image * brightness).astype(np.uint8)
                    accepted = self.accepted(image)
                    self.assertEqual([r['class_label'] for r in accepted], [label])
                    corners = np.array(accepted[0]['corners_tl_tr_br_bl'])
                    self.assertLess(float(np.max(np.linalg.norm(corners-destination, axis=1))), 3)

    def test_invalid_inputs(self):
        for image in (None, np.zeros((0,10,3),np.uint8), np.zeros((10,10),np.uint8), np.zeros((10,10,3),np.float32)):
            with self.subTest(shape=None if image is None else image.shape):
                with self.assertRaises(ValueError):
                    self.detector.detect(image)

if __name__ == '__main__':
    unittest.main(verbosity=2)
