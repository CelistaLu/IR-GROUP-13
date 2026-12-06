# Validation plan

When executing, save the input configuration, actual results, log paths and the pass/fail verdict. The following is a plan and has not been executed yet.

| Case | Expected behaviour |
| --- | --- |
| Single-target end to end | Explore, confirm, register, stop, save results |
| Duplicate ID | Not counted twice, no early completion |
| Too few detections or invalid map transform | Position record not accepted |
| Confirmation success / timeout | Resume the original goal if still valid; otherwise select a new goal |
| Reassessment conditions arise during confirmation | Exploration goal is not switched |
| Baseline information value drops | Goal kept until arrival, failure or timeout |
| Proposed before minimum hold time | No early reassessment or switch |
| Proposed meets switching conditions | Switches only when a reachable alternative meets the threshold |
| Both strategies arrive at a viewpoint | Same bounded sweep performed |
| scan / camera / TF stale | Stop and recover a limited number of times; record a fault after failure |
| Frontiers exhausted with targets missing | End as incomplete after a bounded recheck |
| All required IDs registered | Run-time completion; accuracy left to independent evaluation |
| Time budget / persistent stall | Bounded termination with the reason saved |

After single-module validation, integration validation is done jointly with A/B/D.
