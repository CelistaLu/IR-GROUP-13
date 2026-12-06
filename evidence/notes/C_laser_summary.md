# Historical excerpt from 5 December 2026

This excerpt describes Wu’s initial 95 registrations. The [6 December supplement](../wu/README.md) includes the original Blocked recordings used for the remaining five errors and supersedes the earlier coverage statement.

### 5.1 24 registrations beyond 10 cm: they come from the SLAM pose at confirmation time

**Observation**

- All 24 came from near confirmations and are concentrated on three signs: 16 on the two ELECTRIC signs, 5 on `valve_02` and 2 on `exit_01`; 1 more is on `valve_03`.
- The same sign is offset to the same side in every run:
  - `electric_04` 23/23 offset in +x, median 7.5 cm;
  - `electric_05` 23/23 offset in +x, median 7.1 cm;
  - `valve_02` 12/12 offset in +y, median 8.3 cm.

**Evidence: laser refit**

- The laser scan recorded in the bag at confirmation time is aligned to the simulated walls to re-estimate the robot pose, while the sign's original observation is kept unchanged.
- Of the 95 registrations in the 18 runs that could be refitted, 19 exceeded 10 cm in formal scoring; after the refit all of them came back within 10 cm (maximum 7.3 cm).
- The median error of the 95 registrations dropped from 6.34 cm to 2.37 cm.

**Causes ruled out**

- Ground truth: exactly matches the sign face centre computed from the world file;
- C's three-frame averaging: the three-frame coordinates of 158 registrations are exactly identical;
- TF lookup time: the robot was stationary at confirmation;
- Fixed mounting positions of the laser and camera: consistent with TF.

**Pattern of the pose error**

- In 88 of the 95 registrations, the SLAM-estimated position is offset in +x. The farther from the spawn point, the larger the offset: about 0.6 cm per metre in x and about 0.8 cm per metre in y (correlation coefficients −0.58 and −0.49).
- This is why the same sign is offset to the same side in every run. It looks as if the map were stretched by about 0.6–0.8%; why this happens is still unclear (Section 7, B1).

**Status:** The cause has been traced to the SLAM pose stage; the root cause is still to be investigated. The laser refit can only be used for offline attribution and does not change the formal scores. The lightweight export omitted the bags for the five original Blocked errors. Wu subsequently refitted them using the recovered recordings.

- **Laser refit:** the pose corrections of the two strategies on loop are similar (median 5.1 cm vs 5.4 cm), and after the refit both have 34/34 within 10 cm.
