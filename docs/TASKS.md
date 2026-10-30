# First implementation checklist

## A Sheng Lin
- [ ] Agree camera calibration, marker size/dictionary and optical frame with B/D.
- [ ] Implement image detector and pose validity checks; test positive/negative images.
- [ ] Integrate image topic and save evidence; publish SignDetection.
- [ ] Configure Nav2 with B; verify arrival, cancel acknowledgement and failure with C.

## B Yuxuan Lu
- [ ] Implement Lecture 2 wheel odometry from measured wheel angles; test straight/turn/arc.
- [ ] Check one measurement-noise case and unique odom TF; integrate slam_toolbox.
- [ ] Implement timestamp-matched target transforms; reject unavailable TF.
- [ ] Supply pose/coverage evaluation traces and initial world-map alignment.

## C Yutian Wu
- [ ] Implement safe reachable frontiers and common scoring; persistent-goal Baseline first.
- [ ] Implement confirmation, deduplication, target register, resume and bounded recovery.
- [ ] Test all stop reasons, stale sensors, duplicate IDs and failed confirmation.
- [ ] Add reassessment only in Explore; hold time does not override safety stopping.

## D Zhengpeng Ren
- [ ] Choose existing model; build small world and bridges; verify /clock and measured wheels.
- [ ] Add robot-specific launch/configuration and one-sign scene.
- [ ] Implement actual run_one launch/reset/log capture; existing prepare-run only creates files.
- [ ] Integrate logging, validate complete runs; add offline scoring and plots with B/A/C review.
- [ ] Add three layouts, two starts and a genuinely seeded measurement-noise process.

## Joint gates
- [ ] Import messages and build packages on ROS 2 Jazzy.
- [ ] Run one-sign autonomous MVP, save evidence and verify stopping.
- [ ] Run both strategies with three IDs, including negative/failure cases.
- [ ] Freeze pilot thresholds and common budgets, then run paired formal trials.
- [ ] Review all failures, write report/contributions/AI disclosure and prepare viva.
