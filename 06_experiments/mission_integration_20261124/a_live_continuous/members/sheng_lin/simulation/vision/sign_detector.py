"""Offline RGB sign detector. No ROS, world poses, or instance-ID inference."""
from pathlib import Path
import argparse
import json
import cv2
import numpy as np

LABELS = ('EXIT', 'VALVE', 'ELECTRIC')
HUES = {'EXIT': (35, 89), 'VALVE': (90, 135), 'ELECTRIC': (15, 34)}
WIDTH, HEIGHT = 192, 128

def order_corners(points):
    points = np.asarray(points, np.float32).reshape(4, 2)
    # A convex board with a visible top edge; arbitrary roll is not supported.
    upper = points[np.argsort(points[:, 1])[:2]]
    lower = points[np.argsort(points[:, 1])[2:]]
    return np.array([upper[np.argmin(upper[:, 0])], upper[np.argmax(upper[:, 0])],
                     lower[np.argmax(lower[:, 0])], lower[np.argmin(lower[:, 0])]], np.float32)

def tolerant_f1(observed, expected):
    kernel = np.ones((5, 5), np.uint8)
    a, b = observed.astype(np.uint8), expected.astype(np.uint8)
    if a.sum() < 8 or b.sum() < 8:
        return 0.0
    precision = float((a & cv2.dilate(b, kernel)).sum() / a.sum())
    recall = float((b & cv2.dilate(a, kernel)).sum() / b.sum())
    return 2 * precision * recall / max(precision + recall, 1e-9)

class SignDetector:
    def __init__(self, assets=None):
        assets = Path(assets) if assets else Path(__file__).parent / 'assets'
        self.templates = {}
        for label in LABELS:
            mask = cv2.imread(str(assets / (label + '.png')), cv2.IMREAD_GRAYSCALE)
            if mask is None or mask.shape != (HEIGHT, WIDTH):
                raise ValueError('Missing or malformed artwork template: ' + label)
            self.templates[label] = mask > 127

    def detect(self, image):
        if image is None or image.size == 0 or image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] != 3:
            raise ValueError('Expected a nonempty uint8 BGR image')
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        height, width = image.shape[:2]
        results = []
        for proposal, (lo, hi) in HUES.items():
            mask = cv2.inRange(hsv, (lo, 70, 25), (hi, 255, 255))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                if cv2.contourArea(contour) < 120:
                    continue
                x, y, w, h = cv2.boundingRect(contour)
                result = {'color_proposal': proposal, 'class_label': None,
                          'bbox_xywh': [x, y, w, h], 'valid': False,
                          'reason': 'non_quadrilateral', 'corners_tl_tr_br_bl': None}
                results.append(result)
                if x <= 1 or y <= 1 or x + w >= width - 1 or y + h >= height - 1:
                    result['reason'] = 'clipped_at_image_border'
                    continue
                polygon = cv2.approxPolyDP(contour, .02 * cv2.arcLength(contour, True), True)
                if len(polygon) != 4 or not cv2.isContourConvex(polygon):
                    continue
                corners = order_corners(polygon)
                result['corners_tl_tr_br_bl'] = corners.tolist()
                if min(np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1)) < 10:
                    result['reason'] = 'insufficient_pixel_size'
                    continue
                destination = np.array([[0, 0], [191, 0], [191, 127], [0, 127]], np.float32)
                warp = cv2.warpPerspective(image, cv2.getPerspectiveTransform(corners, destination), (WIDTH, HEIGHT))
                whsv = cv2.cvtColor(warp, cv2.COLOR_BGR2HSV)
                board = (whsv[:, :, 1] >= 70) & (whsv[:, :, 0] >= lo) & (whsv[:, :, 0] <= hi)
                if board.sum() < WIDTH * HEIGHT * .45:
                    result['reason'] = 'insufficient_board_color'
                    continue
                board_value = float(np.median(whsv[:, :, 2][board]))
                if proposal == 'ELECTRIC':
                    foreground = whsv[:, :, 2] < board_value * .55
                else:
                    foreground = (whsv[:, :, 1] < 65) & (whsv[:, :, 2] > max(35, board_value * .85))
                foreground[:4] = False
                foreground[-4:] = False
                foreground[:, :4] = False
                foreground[:, -4:] = False
                text_mask = foreground[102:125, 8:184].astype(np.uint8)
                text_height, text_width = text_mask.shape
                shifted_masks = []
                for dx in range(-8, 9):
                    transform = np.float32([[1, 0, dx], [0, 1, 0]])
                    shifted = cv2.warpAffine(
                        text_mask, transform, (text_width, text_height),
                        flags=cv2.INTER_NEAREST,
                    )
                    shifted_masks.append(shifted > 0)

                scores = {}
                for label, expected in self.templates.items():
                    icon = tolerant_f1(foreground[8:101, 8:184], expected[8:101, 8:184])
                    text_template = expected[102:125, 8:184]
                    text = max(tolerant_f1(mask, text_template) for mask in shifted_masks)
                    scores[label] = {'icon': icon, 'text': text, 'combined': (icon + text) / 2}
                ranking = sorted(LABELS, key=lambda label: scores[label]['combined'], reverse=True)
                best = ranking[0]
                text_ranking = sorted(LABELS, key=lambda label: scores[label]['text'], reverse=True)
                score = scores[best]
                result['artwork_scores'] = scores
                result['board_value'] = board_value
                if best != proposal:
                    result['reason'] = 'color_artwork_disagreement'
                elif text_ranking[0] != proposal or scores[proposal]['text'] - scores[text_ranking[1]]['text'] < .08:
                    result['reason'] = 'text_class_mismatch_or_ambiguous'
                elif score['icon'] < .72 or score['text'] < .65:
                    result['reason'] = 'artwork_or_text_mismatch'
                elif score['combined'] - scores[ranking[1]]['combined'] < .12:
                    result['reason'] = 'ambiguous_artwork'
                else:
                    result.update(class_label=best, valid=True, reason='accepted_2d')
        return results

def annotate(image, results):
    output = image.copy()
    for result in results:
        x, y, w, h = result['bbox_xywh']
        color = (0, 210, 0) if result['valid'] else (0, 100, 255)
        corners = result['corners_tl_tr_br_bl']
        if corners:
            cv2.polylines(output, [np.rint(corners).astype(np.int32)], True, color, 1)
        else:
            cv2.rectangle(output, (x, y), (x+w-1, y+h-1), color, 1)
        text = result['class_label'] or result['reason']
        cv2.putText(output, text, (x, max(12, y-3)), cv2.FONT_HERSHEY_SIMPLEX, .35, color, 1)
    return output

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image', type=Path)
    parser.add_argument('--output', type=Path, required=True, help='Output prefix for JSON and annotated PNG')
    args = parser.parse_args()
    image = cv2.imread(str(args.image))
    if image is None:
        parser.error('Cannot read input image')
    if args.image.resolve() in (args.output.with_suffix('.png').resolve(), args.output.with_suffix('.json').resolve()):
        parser.error('Output must not overwrite the input image')
    results = SignDetector().detect(image)
    payload = {'image': str(args.image), 'stage': 'offline_2d', 'pose_estimated': False,
               'instance_identity_estimated': False, 'detections': results}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.with_suffix('.json').write_text(json.dumps(payload, indent=2) + '\n')
    if not cv2.imwrite(str(args.output.with_suffix('.png')), annotate(image, results)):
        raise RuntimeError('Failed to write annotated image')
    print(json.dumps(payload, indent=2))

if __name__ == '__main__':
    main()
