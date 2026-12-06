# Mission state machine draft

The state names below are implementation suggestions and will be finalised once they agree with the group interfaces.

INIT → EXPLORE → VIEWPOINT_SWEEP → EXPLORE
EXPLORE / VIEWPOINT_SWEEP → CONFIRM → RESUME → EXPLORE
Any active state → HALT_RECOVER → back to the active state or TERMINATED
All required targets registered → COMPLETED
Time budget, bounded frontier recheck exhausted, persistent stall or unrecoverable fault → TERMINATED

## Behaviour that must be kept
- Continuous detection; a new candidate triggers a bounded stationary or rotating confirmation.
- No goal reassessment during CONFIRM.
- The paused goal is saved before confirmation; after success or timeout its validity is checked before resuming.
- After arriving at a viewpoint, both strategies perform the same bounded camera sweep.
- Registration requires repeated valid detections and a valid map transform; deduplication by ID.
- Recovery, confirmation and frontier rechecks must all be bounded by count or time.
- The termination reason is saved; run-time completion and ground-truth-based evaluation success are recorded separately.

To be decided: event priority, the confirmation flow for cancelling navigation, and the recovery state for sensor faults during confirmation.
