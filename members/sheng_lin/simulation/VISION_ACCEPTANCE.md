# Map 3 Vision Acceptance Report

- **2D detection regression.** All 210 frames passed. The detector correctly classified the signs in all 150 positive frames and produced no false positives in the 60 negative frames.
- **Static pose test.** Frames 1, 15, and 30 from `exit01_truth_take01` each yielded one qualifying PnP solution, with an RMS reprojection error of 0.067 px.
- **Gazebo ground-truth comparison.** The robot and sign model poses matched before and after recording within the precision of the exported snapshots. The estimated sign-face center was 1.70 cm from ground truth, and the front-facing normal differed by 2.09°. Both errors were within the proposed acceptance limits of 10 cm and 10°.
- **Acceptance scope.** The test covers 2D detection regression on Map 3 and static pose validation of `exit01` from one stationary viewpoint.

## Reproduce the static pose test

Run the following command from the `simulation` directory:

    python3 vision/pnp_probe.py exit01 15 \
      --bag validation/vision/holdout/exit01_truth_take01

Repeat with frame numbers `1` and `30` to reproduce the other two results.
