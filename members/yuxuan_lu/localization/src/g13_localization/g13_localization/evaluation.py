"""Offline-only truth comparison. Never imported by runtime nodes."""
import math
import numpy as np
from .core import finite


def score_targets(records,truth,alignment,tolerance):
    """alignment = world_from_map: x,y,z,yaw, fixed independently of target fits.

Missing records fail completion; invalid/duplicate records raise, never disappear.
All supplied truth entries are required targets. Time efficiency is C/D's metric.
"""
    finite(tolerance,*[alignment[k] for k in ('x','y','z','yaw')])
    if tolerance <= 0: raise ValueError('tolerance_must_be_positive')
    expected={t['id']:t for t in truth}
    if not expected or len(expected)!=len(truth):raise ValueError('truth_ids_empty_or_duplicate')
    seen=set();out=[];c=math.cos(alignment['yaw']);s=math.sin(alignment['yaw'])
    R=np.array([[c,-s,0],[s,c,0],[0,0,1]])
    shift=np.array([alignment[k] for k in ('x','y','z')])
    for row in records:
        target=row['target_id']
        if target in seen:raise ValueError('duplicate_confirmed_target')
        seen.add(target)
        if target not in expected:raise ValueError('unknown_confirmed_target')
        if row['frame_id']!='map':raise ValueError('expected_map_frame')
        if not row['image_ref']:raise ValueError('missing_evidence')
        position=np.array([float(row[k]) for k in ('x','y','z')]);stamp=float(row['stamp'])
        finite(*position,stamp)
        if stamp<=0:raise ValueError('invalid_confirmation_stamp')
        t=expected[target]
        if t.get('frame')!='world':raise ValueError('truth_must_be_world_frame')
        truth_position=np.array(t['position'],dtype=float)
        if truth_position.shape!=(3,):raise ValueError('invalid_truth_position')
        finite(*truth_position)
        transformed=R@position+shift
        error=float(np.linalg.norm(transformed-truth_position))
        class_ok=row['class_label']==t['class']
        out.append({'target_id':target,'position_error_m':error,'class_correct':class_ok,
                    'correct':bool(class_ok and error<=tolerance)})
    missing=sorted(set(expected)-seen)
    return {'targets':out,'missing_ids':missing,'correct_unique_targets':sum(t['correct'] for t in out),
            'all_required_targets_correct':not missing and all(t['correct'] for t in out),
            'position_tolerance_m':tolerance,
            'note':'Target correctness only; mission time, stopping and completion rate require C/D logs.'}
