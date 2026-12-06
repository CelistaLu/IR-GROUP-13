# Target Registration Module Guide

This is a pure-Python module with no third-party dependencies and no need for ROS. The core file is target_register.py, the simulated demo is demo.py, and the automated tests are test_target_register.py.

## Running
Open PowerShell in C:\workspace\IR_project:

```powershell
python C_Exploration_Mission/03_src/target_register/demo.py
python -m unittest discover -s C_Exploration_Mission/03_src/target_register -p test_target_register.py -v
```

The demo result is written to 05_validation/results/simulated_target_records.json; running the demo again updates this simulated file.

## How the code works
1. TargetRegister([3, 7, 12], min_valid_detections=3) builds the set of required IDs and an empty register. 3 detections is a demo threshold, not a parameter frozen by the group.
2. Confirmation is an evidence summary of one confirmation attempt, containing the ID, valid detection count, transform validity, coordinate frame, x/y and confirmation time.
3. register() checks in order: whether it is a required ID, whether it is already registered, whether the detection count is sufficient, whether the transform is valid, whether it is in map coordinates, and whether the coordinates and time are valid.
4. A failed check returns accepted=False with a specific reason and does not modify the register.
5. A successful check creates an immutable TargetRecord stored in a dictionary keyed by ID. Registering the same ID again is rejected, and the first position and time are kept.
6. missing_ids is "required IDs minus registered IDs"; complete is True only when no IDs are missing.
7. save_json() saves the parameters, records, missing IDs and runtime completion status for later mission control and logging.

## Simulated flow
ID 7 with one detection → rejected; three detections but transform failed → rejected; conditions met → registered; ID 7 seen again → deduplicated; ID 99 → not a mission target; register ID 3 and ID 12 → complete.

## Boundaries with later modules
- This module does not recognise images, compute map transforms, or make the robot stop.
- The confirmation control module is responsible for counting distinct, valid observations within one confirmation attempt and for handling time windows, retries and cooldowns; this module checks its summary. Repeatedly submitting "one detection" does not automatically add up to three.
- transform_valid is provided upstream from time matching and TF validity; this module cannot prove its truth by itself.
- The current map frame name, integer IDs, 2D positions and time in seconds are a local interface draft and must be aligned with teammates before integration. The confirmation time should use a single clock for the whole mission.
- complete means runtime registration is complete; it does not mean a ground-truth-based position accuracy evaluation succeeded.
- Positions are not fused or updated after the first registration; if position refinement is needed later, an update rule should be designed separately.
- The JSON is a result snapshot; resuming a mission from the snapshot is not currently supported.
