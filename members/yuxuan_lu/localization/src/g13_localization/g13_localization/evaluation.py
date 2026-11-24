"""Offline-only truth comparison. Never imported by runtime nodes.

Runtime IDs are opaque run-local strings. Class/position matching is an offline
one-to-one assignment, not an online identity source or a fitted map alignment.
"""
import math
import numpy as np
from .core import finite


def _text(value, reason):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(reason)
    return value


def _inputs(records, truth, alignment, tolerance):
    finite(tolerance, *[alignment[k] for k in ('x', 'y', 'z', 'yaw')])
    if tolerance <= 0:
        raise ValueError('tolerance_must_be_positive')
    expected = {}
    for item in truth:
        key = _text(item['id'], 'invalid_truth_id')
        if key in expected:
            raise ValueError('truth_ids_empty_or_duplicate')
        if item.get('frame') != 'world':
            raise ValueError('truth_must_be_world_frame')
        position = np.asarray(item['position'], dtype=float)
        if position.shape != (3,):
            raise ValueError('invalid_truth_position')
        finite(*position)
        expected[key] = {'position': position,
                         'class': _text(item['class'], 'invalid_truth_class')}
    if not expected:
        raise ValueError('truth_ids_empty_or_duplicate')
    c, s = math.cos(alignment['yaw']), math.sin(alignment['yaw'])
    rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    shift = np.array([alignment[k] for k in ('x', 'y', 'z')], dtype=float)
    seen, predictions = set(), []
    for row in records:
        key = _text(row['target_id'], 'invalid_confirmed_target_id')
        if key in seen:
            raise ValueError('duplicate_confirmed_target')
        seen.add(key)
        if row['frame_id'] != 'map':
            raise ValueError('expected_map_frame')
        _text(row['image_ref'], 'missing_evidence')
        label = _text(row['class_label'], 'invalid_confirmed_class')
        position = np.array([float(row[k]) for k in ('x', 'y', 'z')])
        stamp = float(row['stamp'])
        finite(*position, stamp)
        if stamp <= 0:
            raise ValueError('invalid_confirmation_stamp')
        transformed = rotation @ position + shift
        finite(*transformed)
        predictions.append({'target_id': key, 'class_label': label,
                            'world_position': transformed})
    return predictions, expected


def _assignment(predictions, expected, tolerance):
    """Maximum cardinality, then minimum total 3-D distance within the gate.

    Exact bitmask DP is small for this project's 3/6 truth boards. Predictions
    and truth IDs are sorted only to make equal-cost ties reproducible. IDs do
    not establish correspondence. Extra predictions can always stay unmatched.
    """
    truth_ids = sorted(expected)
    ordered = sorted(predictions, key=lambda p: p['target_id'])
    # mask -> (sum of distances, tuple of (prediction ID, truth index)).
    states = {0: (0.0, ())}
    for row in ordered:
        candidates = []
        for j, key in enumerate(truth_ids):
            item = expected[key]
            if row['class_label'] == item['class']:
                distance = float(np.linalg.norm(row['world_position'] - item['position']))
                if distance <= tolerance:
                    candidates.append((j, distance))
        updated = dict(states)  # this prediction may remain unmatched
        for mask, (cost, pairs) in states.items():
            for j, distance in candidates:
                if mask & (1 << j):
                    continue
                new_mask = mask | (1 << j)
                candidate = (cost + distance, pairs + ((row['target_id'], j),))
                if new_mask not in updated or candidate < updated[new_mask]:
                    updated[new_mask] = candidate
        states = updated
    best_mask = min(states, key=lambda mask: (-mask.bit_count(), *states[mask]))
    return {key: truth_ids[j] for key, j in states[best_mask][1]}


def score_targets(records, truth, alignment, tolerance, *, matching='class_position'):
    """Score final records with opaque runtime IDs (default) or legacy fixed IDs.

    alignment is independently fixed world_from_map: x,y,z,yaw. Never fit it
    from the target records. tolerance is a frozen 3-D correctness/matching gate
    in metres, shared across strategies. All supplied truth boards are required.

    Class-position mode maximizes the number of one-to-one same-class matches
    within tolerance, then minimizes total distance. Unmatched predictions count
    as false positives and unmatched truth boards as false negatives. A wrong
    class or out-of-gate position cannot become a successful match. Duplicate
    runtime IDs and malformed records are validation errors, never dropped.

    This is joint class-and-location correctness, not independent classification
    accuracy or mission success. Legacy matching='id' retains fixed-ID scoring.
    """
    if matching not in ('class_position', 'id'):
        raise ValueError('unknown_matching_mode')
    predictions, expected = _inputs(records, truth, alignment, tolerance)
    if matching == 'id':
        return _score_ids(predictions, expected, tolerance)
    assignment = _assignment(predictions, expected, tolerance)
    output = []
    for row in predictions:
        key = row['target_id']
        truth_id = assignment.get(key)
        matched = truth_id is not None
        error = (float(np.linalg.norm(row['world_position'] - expected[truth_id]['position']))
                 if matched else None)
        output.append({'target_id': key, 'class_label': row['class_label'],
                       'matched_truth_id': truth_id,
                       'position_error_m': error,
                       'class_correct': True if matched else None,
                       'correct': matched,
                       'reason': 'matched' if matched else 'unmatched_class_or_distance_or_extra',
                       'world_position': row['world_position'].tolist()})
    matched_truth = set(assignment.values())
    missing = sorted(set(expected) - matched_truth)
    extra = sorted(row['target_id'] for row in predictions if row['target_id'] not in assignment)
    tp, fp, fn = len(assignment), len(extra), len(missing)
    precision = tp / (tp + fp) if tp + fp else 0.0
    recall = tp / (tp + fn)
    return {'matching_mode': matching, 'targets': output, 'missing_ids': missing,
            'unmatched_prediction_ids': extra, 'correct_unique_targets': tp,
            'true_positive_count': tp, 'false_positive_count': fp, 'false_negative_count': fn,
            'precision': precision, 'recall': recall,
            'f1': 2 * tp / (2 * tp + fp + fn),
            'all_required_targets_correct': fn == 0 and fp == 0,
            'position_tolerance_m': tolerance,
            'matching_policy': 'maximum-cardinality then minimum-total-3d-distance; same class and distance <= tolerance; deterministic ties',
            'note': 'Offline joint class/location correctness only. Runtime IDs remain unchanged. Matched class_correct is conditional on class matching, not classification accuracy. Mission time, stopping and completion require C/D logs.'}


def _score_ids(predictions, expected, tolerance):
    """Legacy ID-based behavior for callers with independently known fixed IDs."""
    output, seen = [], set()
    for row in predictions:
        key = row['target_id']
        if key not in expected:
            raise ValueError('unknown_confirmed_target')
        seen.add(key)
        error = float(np.linalg.norm(row['world_position'] - expected[key]['position']))
        class_ok = row['class_label'] == expected[key]['class']
        output.append({'target_id': key, 'position_error_m': error,
                       'class_correct': class_ok, 'correct': bool(class_ok and error <= tolerance)})
    missing = sorted(set(expected) - seen)
    return {'matching_mode': 'id', 'targets': output, 'missing_ids': missing,
            'correct_unique_targets': sum(row['correct'] for row in output),
            'all_required_targets_correct': not missing and all(row['correct'] for row in output),
            'position_tolerance_m': tolerance,
            'note': 'Legacy fixed-ID correctness only; mission time, stopping and completion require C/D logs.'}
