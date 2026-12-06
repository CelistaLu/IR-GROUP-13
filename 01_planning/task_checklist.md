# Task checklist

## First 48 hours: interface alignment
- [ ] Confirm with A the interfaces for detection candidates, relative pose, and Nav2 goal sending/cancellation/feedback.
- [ ] Confirm with B the interfaces for map, pose, TF, target map coordinates and time matching.
- [ ] Confirm with D the sensor health status, simulation launch, run budget and log fields.
- [ ] Settle module languages, ROS 2 package structure and integration responsibilities.

## Single-target MVP
- [ ] Extract frontiers from the map of an unknown environment and filter out unreachable candidates.
- [ ] Select and send exploration goals; handle arrival, failure and timeout.
- [ ] Receive detections continuously; when a new candidate appears, pause exploration and perform a bounded confirmation.
- [ ] Use repeated valid detections and a valid map transform as preconditions for registration.
- [ ] Register one target, stop the mission, and save the result and termination reason.

## Core features
- [ ] Baseline keeps its goal until arrival, failure or timeout.
- [ ] Proposed reassesses after a minimum hold time; it switches only when the current information value is below the threshold and an eligible reachable alternative exists.
- [ ] Both strategies share scoring, perception, navigation, recovery and the bounded camera sweep after arriving at a viewpoint.
- [ ] Reassessment is paused during confirmation; after confirmation succeeds or times out, the original goal is resumed if it is still valid.
- [ ] Implement ID deduplication, limited confirmation retries and cooldown.
- [ ] Run-time completion only when every required ID has an accepted position record.
- [ ] Implement termination conditions such as time budget, bounded frontier recheck exhausted, persistent stall and unrecoverable fault.
- [ ] Perform a bounded stop and recovery for stale scan, camera or TF.
- [ ] Record the run as incomplete when frontiers are exhausted but targets are still missing.

## Validation and delivery
- [ ] Execute 05_validation/cases/validation_plan.md.
- [ ] Freeze thresholds after the pilots and save the frozen configuration version.
- [ ] Take part in 3 layouts × 2 start points × 3 noise seeds × 2 strategies = 36 paired runs.
- [ ] Keep failed runs; do not count early failure as an efficiency gain.
- [ ] Submit code, configuration, validation evidence and report sections, and complete a peer review with one teammate.
