"""Reproduce development results; this is not formal holdout acceptance."""
from pathlib import Path
import argparse, hashlib, json, time
import cv2
import numpy as np
from sign_detector import SignDetector, annotate
from test_sign_detector import FIXTURES


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    args.output.mkdir(parents=True, exist_ok=True)
    detector = SignDetector()
    expected = dict(FIXTURES, electric04=None, north_front=None)
    report = {'evaluation': 'development_regression_only', 'formal_acceptance': False,
              'pose_validated': False, 'instance_identity_validated': False,
              'source_sha256': {}, 'samples': []}
    for path in (root/'vision').glob('*.py'):
        report['source_sha256'][path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
    cells = []
    for name, label in expected.items():
        path = root / 'validation/blocked/2026-11-16' / (name+'.png')
        image = cv2.imread(str(path))
        start = time.perf_counter()
        results = detector.detect(image)
        elapsed_ms = (time.perf_counter()-start)*1000
        accepted = [r['class_label'] for r in results if r['valid']]
        passed = accepted == ([] if label is None else [label])
        entry = {'sample': name, 'input_sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                 'expected_class': label, 'accepted_classes': accepted,
                 'passed': passed, 'elapsed_ms': elapsed_ms, 'detections': results}
        report['samples'].append(entry)
        (args.output/(name+'.json')).write_text(json.dumps(entry, indent=2))
        output = annotate(image, results)
        cv2.imwrite(str(args.output/(name+'.png')), output)
        cell = np.full((276,320,3), 240, np.uint8)
        cell[36:276] = output
        cv2.putText(cell, name, (5,14), cv2.FONT_HERSHEY_SIMPLEX, .43, (0,0,0), 1)
        cv2.putText(cell, ('PASS: '+(','.join(accepted) or 'no acceptance')) if passed else 'FAIL',
                    (5,30), cv2.FONT_HERSHEY_SIMPLEX, .43, (0,120,0) if passed else (0,0,200), 1)
        cells.append(cell)
    report['passed'] = all(x['passed'] for x in report['samples'])
    report['positive_samples_passed'] = sum(x['passed'] for x in report['samples'] if x['expected_class'])
    report['negative_samples_passed'] = sum(x['passed'] for x in report['samples'] if x['expected_class'] is None)
    while len(cells) % 3:
        cells.append(np.full((276,320,3),240,np.uint8))
    sheet = np.vstack([np.hstack(cells[i:i+3]) for i in range(0,len(cells),3)])
    cv2.imwrite(str(args.output/'overview.png'),sheet)
    (args.output/'summary.json').write_text(json.dumps(report,indent=2))
    print('Development only:', report['positive_samples_passed'], '/ 5 positives,',
          report['negative_samples_passed'], '/ 2 negatives; pass =', report['passed'])
    if not report['passed']:
        raise SystemExit(1)

if __name__ == '__main__':
    main()
