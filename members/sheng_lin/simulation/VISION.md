# RGB sign detection: first milestone

Branch: features/A_vision, based on blocked-map acceptance commit 571156d.
This milestone implements offline 2D detection from actual camera RGB images.
It does not yet implement relative pose, ROS detection publication, instance
association, autonomous exploration, or full mission acceptance.

## Inputs and outputs

Run from the simulation directory with system Python (tested OpenCV 4.6.0 and
NumPy; no additional installation):

    python3 vision/sign_detector.py path/to/image.png --output /tmp/detection

The input is a BGR uint8 image when calling SignDetector.detect directly;
cv2.imread converts a PNG to that convention. The CLI writes /tmp/detection.json
and /tmp/detection.png. Each candidate contains a bounding box, ordered board
corners (top left, top right, bottom right, bottom left), proposed color class,
artwork scores, a 2D valid flag, and an explicit accept/reject reason.
A valid flag here means accepted_2d only. It is not SignDetection.valid and must
not be presented as a valid measured 3D pose. Pose and instance-ID estimation
are explicitly false in CLI output.

Color proposes EXIT (green), VALVE (blue), or ELECTRIC (yellow). A convex
four-corner outline is rectified to 192 x 128 pixels. Both the icon and printed
word are checked against known class artwork. Text must independently identify
the same class with a margin. Color alone cannot produce an accepted detection.
The runtime loads only three class masks, not sign-instance JSON, scene SDF,
simulator poses, SLAM target locations, or ground-truth identities.

Known artwork masks can be rebuilt offline with:

    python3 vision/bake_artwork.py

This asset build reads only the three class DAE meshes. The manifest records
source SHA-256 hashes. Physical artwork dimensions are 0.48 x 0.32 m. No instance
positions are used. This is a known-artwork detector, not general OCR or a learned
open-world sign classifier. No ArUco markers were introduced.

## Verified development checks

    python3 vision/test_sign_detector.py
    python3 vision/evaluate_development.py --output validation/vision/development

Nine test groups cover the seven real camera fixtures, plain color negatives,
missing icon/text, wrong color/artwork, mixed icon/text, invalid inputs, and
synthetic mild perspective/brightness changes with corner-error checks.
The seven real fixtures include five correct complete-board positives, one
border-clipped ELECTRIC rejection, and one northern-blocker negative.
The annotated overview, per-image JSON, input/source hashes, timings, and summary
are in validation/vision/development. The evaluator returns nonzero on a mismatch.

These images were used during development. A 5/5 fixture result is not a measured
90-percent detection rate, nor independent holdout acceptance. Synthetic tests
are regression checks, not evidence of real-scene robustness. The initial mixed
icon/text regression exposed an over-permissive combined score; requiring the
word to independently agree corrected it.

## Current limits

- Upright, fully visible planar boards with separable saturated color and enough
  pixels are required. Border clipping and malformed/non-convex outlines reject.
- Severe perspective, arbitrary roll, motion blur, reflections, strong shadows,
  tiny targets, partial occlusion and distractors need independent evaluation.
- Two signs of the same class are visually identical. Class is not a unique ID.
- Four contour corners have not yet been validated for metric 3D pose accuracy.
- Timing in the development report is an offline per-image sample, not a
  sustained ROS throughput or latency claim.
- The five visible positive instances do not replace the six-instance mission
  denominator; the northern hidden VALVE remains part of the negative scenario.

## Next gates

1. Freeze detector revision and thresholds before independent data collection.
   Collect at least 30 fresh stopped-camera frames for each of the five reachable
   positive views, plus at least 30 wall/blocker negative frames. Keep acquisition
   timestamps, exact CameraInfo matches, optical frame, odometry stop evidence,
   annotated results and failure reasons. Separate sequences from development;
   repeated frames at one static view demonstrate repeatability only.
2. Require at least 27/30 correct accepted 2D classes at each positive view and
   zero accepted signs in the negative set. Do not count clipped boards as valid
   positives. Also test distance, obliquity and illumination changes; report the
   measured operating envelope rather than claiming the camera far clip as range.
3. Add calibrated planar PnP with explicit sign-centre/board-face offset and
   orientation convention. Check positive depth, ambiguity, normalized quaternion,
   and reprojection RMS. Initial targets are <= 2 px RMS, <= 0.10 m position error,
   and <= 10 degrees orientation error against an isolated offline evaluator.
   Ground truth is for evaluation only and must never enter the detector.
4. Adapt to B's existing g13_interfaces/SignDetection, using acquisition stamp,
   inspection_camera_optical_frame, class_label, camera_pose, image_ref and
   measured reprojection error. Agree on unknown/associated target_id semantics;
   do not fabricate unique instance IDs from class or saved coordinates.
5. B validates time-correct map projection; C validates multi-view instance
   association and autonomous mission termination. Full third-map acceptance
   remains incomplete until the corresponding gates and evidence pass.

The existing BLOCKED_SCENARIO.md, world geometry, robot model, camera helper and
camera acceptance evidence remain the baseline for these next gates.

Reference: OpenCV geometric transforms documentation:
https://docs.opencv.org/4.12.0/da/d6e/tutorial_py_geometric_transformations.html
