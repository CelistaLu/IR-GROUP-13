# mission_control: Pure-Python Mission State Machine

This directory implements a deterministic `event → new state, action list, transition record` core. The ROS 2 node executes the actions and persists the results. The core tests use simulated events; online validation uses Gazebo simulation.

The Baseline strategy and the en-route reassessment strategy (Proposed) share `MissionMachine`. The strategy entry point is `strategy.reassess(context)` during normal navigation.

## Sign confirmation and registration in version 4

When a confirmation window starts, signs are grouped by the horizontal distance between the robot base and the estimated sign position. The near limit is 2.5 m and the maximum incidence angle on the sign face is 60°. Each sign has 4 near attempts and a separate allowance of 4 far failures.

| When | How the state machine and node handle it |
| --- | --- |
| First successful far confirmation | Store the sign's position, evidence and confirmation time as provisional. Keep the near attempts, block further far confirmations, and schedule a near revisit. |
| Choosing a revisit point for a provisional sign | Try square-on to the sign face first. The candidate point is at most 2.25 m from the sign, leaving 0.25 m for the navigation (Nav2) arrival tolerance. If the near point is unreachable, the far evidence is kept. |
| After stopping, before confirmation starts | Re-evaluate the distance from the pose at standstill. If a sign triggered as near is already beyond 2.5 m at standstill, and the far allowance is used up or a provisional entry already exists, abandon this confirmation without consuming an attempt and resume the original task (transition reason `confirmation_range_unavailable`). Version 3 counted this case as one near attempt. |
| Arriving at the revisit point | The node checks the same 60° incidence angle and does not start confirmation if it is exceeded (`revisit_arrival`, reason `sign_too_oblique`). Version 3 did not check the angle on arrival at the revisit point. |
| Successful near confirmation | Submit registration with the near evidence. After the receipt is accepted, discard the sign's provisional evidence. |
| Mission end | The end condition only looks at accepted registrations. When frontiers and revisits are exhausted, the exploration-exhausted reason is used. Other exits such as budget, stagnation and fault also register any remaining provisional evidence as a fallback before writing the result, keeping the original end reason. |

In `targets.json`, `confirm_source` is `near` or `far_fallback`, and `confirm_distance_m` is the horizontal distance when the confirmation window started. `first_confirmed_at` records the simulation time when that evidence was confirmed. The summary uses `provisional_count` and `provisional_ids` to count signs that were ever provisional, and `far_fallback_count` and `far_fallback_ids` to count signs actually registered as a fallback.

`START_CONFIRM.attempt` carries the number of near attempts used. When there has been no near attempt yet, `attempt` of a far window shows 0. To identify far windows and read the far count, look at `far` and `far_attempts`.

## Files and tests

| File | Purpose |
| --- | --- |
| `state_machine.py` | States, events, actions, central configuration, state machine and transition records |
| `strategies.py` | `Goal`, strategy context, `Decision`, strategy protocol and Baseline |
| `test_state_machine.py` | `unittest` simulated-event tests, including a fake strategy |

Run from the project root; there are no third-party dependencies:

```powershell
python -B -m unittest discover -s 03_src/mission_control -p "test_*.py" -v
```

You can also run `python -B -m unittest -v` in this directory. `-B` prevents bytecode caches from being written. Only the counts and results in the test output are evidence of actual execution.

## Interface and clock

```python
from state_machine import MissionMachine, Event, EventKind, ActionKind
from strategies import Goal

machine = MissionMachine(required_ids=[7, "valve-A"], start_time=0.0)
step = machine.dispatch(Event(EventKind.SYSTEM_READY, at=0.1))
request = next(a for a in step.actions if a.kind == ActionKind.SELECT_GOAL)

# External frontier selection result; the goal content is opaque data to the core.
step = machine.dispatch(Event(
    EventKind.GOAL_SELECTED, at=0.2, token=request.token,
    data={"goal": Goal("frontier-P", {"x": 1.0, "y": 2.0})},
))
assert step.state.value == "EXPLORE"
assert step.phase.value == "NAVIGATING"
# Only now does the external executor carry out the SEND_NAV in step.actions.
```

- `dispatch(event)` processes one event; `dispatch_many(events)` processes a batch of events with the same timestamp. The caller must wait until the whole batch is processed before executing the returned actions, and must not send robot commands while processing.
- `Step` returns `state`, `phase`, `actions` and `records`, all value objects/tuples; the machine itself keeps the runtime state and `history`. Callers should treat the `data` of events/actions as read-only and not modify objects that have been submitted.
- `Event.at` and `start_time` are seconds on the same time base, passed in from outside; they must be non-negative, finite and monotonically non-decreasing. A batch must share the same timestamp. The core does not read the wall clock or the ROS clock.
- The caller must keep delivering `TICK`; without events, the pure core never fires timers by itself. The total budget is checked on every input; other timers are driven by ticks, and cancellation, confirmation, navigation arrival, goal selection, goal validity and recovery receipts also check their own deadlines. Expiry uses `now >= deadline`.
- IDs only need to be hashable and comparable for equality; they are not sorted and not coerced to integers. Mixed integers, strings, tuples, etc. are supported. The list of required IDs must be non-empty and unique; this core targets search-for-target missions and does not use an empty list to mean pure-exploration success.
- Each goal selection, navigation, cancellation, sweep, confirmation, validity check and registration submission gets a new integer `token`. The corresponding receipt must carry back the original token; receipts with an old token do not affect new operations.

## States

| State | Meaning |
| --- | --- |
| `INIT` | Waiting for the external report that the system is ready |
| `EXPLORE / SELECTING` | Requesting a goal, or waiting for the next bounded recheck after no candidate |
| `EXPLORE / NAVIGATING` | The current navigation goal is executing; the only place where the strategy may be called |
| `EXPLORE / WAIT_CANCEL` | Waiting for cancellation to finish because of a candidate confirmation or a strategy switch |
| `VIEWPOINT_SWEEP` | Bounded sweep after arrival; after a candidate is found, it may wait for cancellation in this state |
| `CONFIRM` | Bounded confirmation started after cancellation is acknowledged |
| `RESUME` | Waiting for the external judgement of whether the paused goal is still valid |
| `HALT_RECOVER` | Stop, acknowledge cancellation, wait for health to recover, and validate the old goal if needed |
| `COMPLETED` | All required IDs have external registration confirmation; the run is complete |
| `TERMINATED` | Ended incomplete because of budget, exploration exhaustion, stagnation or fault |

`phase` only has a value in EXPLORE. Waiting for cancellation is not an extra top-level state; its specific purpose is kept internally. Terminal states absorb all later events, return no actions, and do not save again or change state.

## Input events

Unless stated otherwise, events need no `data`. Events carrying a receipt must have a matching token.

| Event | token / data | Meaning |
| --- | --- | --- |
| `SYSTEM_READY` | none | System ready |
| `GOAL_SELECTED` | selection token; `goal: Goal` | A valid navigation goal has been selected externally |
| `NO_GOAL` | selection token | No usable goal in this recheck |
| `NAV_ARRIVED / NAV_FAILED / NAV_TIMEOUT` | navigation token | Result of the current navigation |
| `CANCEL_ACK / CANCEL_FAILED` | cancellation token | Cancellation finished, or cancellation could not be confirmed |
| `SWEEP_DONE` | sweep token | Sweep finished |
| `SWEEP_FAILED` | sweep token; may carry `status, error` | The rotation action has ended without completing (rejected or aborted, e.g. Nav2 Spin 703 collision ahead) |
| `CANDIDATE` | `target_id` | A candidate of a required sign was found externally |
| `CONFIRM_SUCCEEDED` | confirmation token; may carry `evidence` | Confirmation completed externally; the evidence is passed unchanged to the registration executor |
| `CONFIRM_FAILED / CONFIRM_TIMEOUT` | confirmation token | Confirmation failed or timed out |
| `SENSOR_STALE / SENSOR_RECOVERED` | none | Sensor/TF became stale, or the external side reports that recovery can proceed |
| `BUDGET_EXHAUSTED / FATAL` | none | Budget exhausted or unrecoverable fault |
| `TICK` | may carry the online context `data` the strategy needs | Check deadlines, rechecks, and call the strategy when allowed |
| `REGISTRATION_RESULT` | registration token; `accepted: bool` | **New registration receipt**, so that a successful confirmation is not mistaken for a successful registration |
| `REGISTERED_IDS` | `ids: iterable set of IDs` | **New trusted registration snapshot**; only the required IDs in it are accumulated |
| `GOAL_VALIDATED` | validity-check token; `valid: bool` | **New external goal-validity receipt** |

`REGISTERED_IDS` is provided by the registration module adapter and must not be generated from detection messages or ground truth. It is a cumulative fact and does not revoke accepted registrations. Unknown registration tokens are not counted, and duplicate receipts are not accumulated twice.

## Output actions

| Action | Content / external responsibility |
| --- | --- |
| `SELECT_GOAL` | Call the shared frontier selector and return the goal or no-goal event for this token; a selection after a navigation failure/timeout carries `failed_goal` so that the adapter can defer that goal |
| `SEND_NAV` | `goal`; the navigation result uses this action's token |
| `CANCEL_NAV` | `nav_token`, possibly None; after stopping the original navigation/sweep, reply with the cancellation action's token |
| `START_SWEEP` | `goal, deadline`; run the shared bounded sweep |
| `START_CONFIRM` | Run a bounded confirmation, recording the near count, the far flag and the far count |
| `STORE_PROVISIONAL` / `DISCARD_PROVISIONAL` | Store far evidence provisionally, or release that evidence after a near registration is accepted |
| `SUBMIT_REGISTRATION` | Submit registration with near evidence or with the fallback evidence at mission end |
| `VALIDATE_GOAL` | `goal`; ask the external side to return validity under the current online conditions |
| `STOP` | Stop the robot, including motion during a sweep/confirmation |
| `SAVE_RESULT` | `completed, reason, registered_ids, missing_ids`; persisted externally |

**The cancellation receipt is the barrier for action handover.** The executor must make sure the old operation can no longer control the robot before reporting `CANCEL_ACK`; merely "having sent a cancel request" is not enough. Even with no active navigation, it should perform an idempotent stop and reply to the cancel request, to cover candidates found during goal selection and sweeps. The core does not perform the actual stop, and issuing STOP cannot be taken as proof that the physical robot has stopped.

## Main transition table

| Original state / condition | Event | New state and actions |
| --- | --- | --- |
| INIT | System ready | EXPLORE/SELECTING; request goal |
| SELECTING | Goal selected | NAVIGATING; send navigation |
| SELECTING | No goal, rechecks remaining | Stay; request goal when the recheck time comes |
| SELECTING | No goal on the first check and all bounded rechecks | TERMINATED; `exploration_exhausted_incomplete` |
| NAVIGATING | Arrived | VIEWPOINT_SWEEP; start sweep |
| VIEWPOINT_SWEEP | Sweep finished (including completion arriving after the deadline) | EXPLORE/SELECTING; request goal |
| VIEWPOINT_SWEEP | Sweep failed | EXPLORE/SELECTING; request goal, do not retry this viewpoint's sweep, do not enter recovery |
| VIEWPOINT_SWEEP | Sweep timed out | STOP, cancel; after the receipt, EXPLORE/SELECTING. Recovery is entered only if the receipt is not confirmed |
| EXPLORE or VIEWPOINT_SWEEP | New confirmable candidate | Save goal, STOP, cancel; wait for receipt |
| Waiting for candidate cancellation | Cancellation acknowledged | CONFIRM; only now does the confirmation timer start |
| Waiting for cancellation | Cancellation failed/expired | HALT_RECOVER; STOP, re-establish the cancellation barrier |
| CONFIRM | Confirmation succeeded | Near: submit registration; far: store provisionally and queue a revisit. Then resume the original task |
| CONFIRM | Failed/timed out | Count failure and cooldown; RESUME; request validity |
| CONFIRM, candidate found during a sweep | Success/failure/timeout | No RESUME, no validity request; after STOP, restart one bounded sweep at the original viewpoint |
| NAVIGATING | Navigation failed, or arrived after the navigation deadline | EXPLORE/SELECTING; request goal directly (with `failed_goal`), do not enter recovery |
| NAVIGATING | Navigation timed out (event or tick expiry) | WAIT_CANCEL; STOP, cancel old navigation; request goal after cancellation is acknowledged, do not enter recovery |
| RESUME | Old goal valid | EXPLORE/NAVIGATING; send a new navigation request |
| RESUME | Old goal invalid/validation timed out | EXPLORE/SELECTING; request goal |
| RESUME, no saved goal | tick | EXPLORE/SELECTING; request goal |
| NAVIGATING, hold time and reassessment interval reached | tick, strategy holds | Continue navigation |
| Same as above | tick, strategy switches goal | WAIT_CANCEL; STOP, cancel old goal; send the new goal only after cancellation is acknowledged |
| Active state | Sensor/TF stale | HALT_RECOVER; save source state, STOP, cancel |
| HALT_RECOVER | Cancellation finished and health recovered | Return to source; a navigation goal additionally needs an external validity check |
| Recovery from CONFIRM | Health recovered and cancellation finished | Count one confirmation failure; RESUME, do not continue the old confirmation |
| Recovery from a sweep | Same as above | Restart one bounded sweep |
| Any non-terminal state | All required IDs confirmed as registered | COMPLETED; STOP, save success result |
| Any non-terminal state | Budget exhausted/unrecoverable fault | TERMINATED; STOP, save incomplete result |
| Any terminal state | Any event | Stay terminal; no new actions |

Navigation failure and navigation timeout are ordinary exploration results: they do not enter HALT_RECOVER, do not use `recovery_limit`, and do not need `SENSOR_RECOVERED`; failed goals are not retried implicitly. Consecutive failures are still bounded by the stagnation timer and the total budget. Only if the cancellation after a navigation timeout is not confirmed does it enter recovery, and after recovery it selects a new goal through RESUME. Sweep failure and sweep timeout are likewise ordinary exploration results: no recovery and no retry at this viewpoint (changed on 2026-11-26, see note 9); a goal-selection interface timeout still enters bounded recovery. A goal that was executing normally before a sensor failure needs external validation before it can be resumed. Repeated SENSOR_STALE does not increase the count of the same recovery cycle and does not extend the recovery deadline.

## Priority of simultaneous events

`dispatch_many` sorts stably:

1. Budget exhausted / unrecoverable fault.
2. Sensor or TF stale.
3. All required IDs registered after the registration facts are updated.
4. New candidate.
5. Operation receipts such as navigation, ready, recovery, validity receipts.
6. Goal-switch evaluation in a tick.

Events of equal priority keep the caller's input order. After a higher-priority control event is handled, lower-priority control events in the same batch are not executed, and `suppressed_by_higher_priority` is recorded. For example, if a candidate and a navigation arrival occur together, it first cancels and waits for acknowledgement; it does not start a sweep at the same time. Ignored invalid events such as duplicate candidates or old tokens do not suppress other events.

Two special cases are handled explicitly:

- **Only some IDs registered** does not suppress navigation arrival or other events in the same batch; only "all registered" ends the mission.
- **Sensor stale and successful registration occur together**: this batch goes to HALT_RECOVER first but keeps the registration facts; the next input rechecks the completion condition. If the next batch still contains SENSOR_STALE, the sensor failure is again handled first. When budget/unrecoverable fault and registration completion are in the same batch, the run terminates as incomplete, and the result is not amended in the terminal state.

Separate consecutive calls to `dispatch` cannot foresee the next event; truly simultaneous events must be batched by the caller. Suppressed control events are not queued internally for replay; new cancellation/validation requests generate new receipts, preventing old results from driving a task that has changed.

## Default configuration

State machine deadlines are in the immutable `Config`. The node uses `sign.*` to configure the sign viewing angle and retry counts; both strategies share the parameter values in the table below. The parameters actually in effect for each run are saved in `run_context.json`.

| Field | Default | Meaning |
| --- | --- | --- |
| `mission_budget_s` | 600 | Total budget counted from start_time |
| `navigation_timeout_s` | 60 | Deadline for each navigation request |
| `cancel_timeout_s` | 5 | Time to wait for cancellation to finish |
| `sweep_timeout_s` | 20 | Limit for each sweep |
| `confirmation_timeout_s` | 10 | Confirmation limit counted from the end of cancellation |
| `confirmation_retries` | 1 | Extra windows allowed in one stop after the first failure |
| `sign.cooldown_s` / `sign.movement_m` | 2 s / 0.2 m | Interval and movement distance needed to re-trigger after a failure |
| `sign.max_attempts` / `sign.max_far_attempts` | 4 / 4 | Near attempts per sign and the separate far-failure allowance |
| `sign.max_confirm_range_m` / `sign.max_confirm_incidence_deg` | 2.5 m / 60° | Near boundary and maximum incidence angle when the sign face normal is known |
| `recovery_limit` | 3 | Maximum number of recovery cycles allowed over the whole run; ordinary navigation failures/timeouts are not counted |
| `recovery_timeout_s` | 20 | Total time limit for each recovery cycle |
| `goal_validation_timeout_s` | 5 | Limit for waiting for old-goal validity |
| `registration_timeout_s` | 5 | Limit for waiting for a registration receipt |
| `selection_timeout_s` | 10 | Limit for waiting for one goal-selection result |
| `no_goal_rechecks` | 3 | Extra rechecks after the first NO_GOAL; at most 4 no-goal results in total |
| `no_goal_recheck_interval_s` | 2 | Interval to wait before rechecking after no goal |
| `stagnation_timeout_s` | 120 | Limit without mission-level progress; time stopped for signs is not counted (see note 10) |
| `minimum_hold_s` | 5 | Earliest time after each navigation start at which reassessment is allowed |
| `reassess_interval_s` | 1 | Minimum interval between strategy calls |

After a successful recovery, the whole-run recovery count is kept. Registered IDs, IDs awaiting a registration receipt, IDs in cooldown and non-mission IDs never trigger a new confirmation. Once near attempts are exhausted, retries stop; existing provisional evidence can serve as a fallback at mission end.

"Progress" here uses a conservative mission-level definition: system ready, navigation arrival, sweep completion and an accepted registration receipt update the timer; a sweep failure does not count as progress; switching goals, retries and sending navigation do not reset the stagnation timer. Time stopped for signs (waiting to settle, turning, confirming) is deducted from the timer; see note 10. The core has no distance- or odometry-based progress judgement; progress events can be defined separately in the future.

## Strategy boundary

`ReassessmentContext(now, goal, goal_started_at, data)` is only created during normal NAVIGATING when no cancellation is pending. CONFIRM, VIEWPOINT_SWEEP, RESUME, INIT, HALT_RECOVER and SELECTING never call the strategy.

`BaselineStrategy.reassess` always returns `Decision.hold()`. Other strategies may return `Decision.switch(Goal(...))`. A goal ID equal to the current one is treated as holding. The fake strategy is only used to verify the cancellation handover and does not judge information gain or reachability; the future Proposed should implement its computation behind this interface, with online data supplied externally, and both strategies share the frontiers. A strategy exception or illegal return value stops the run and saves a fault result.

Resuming an old goal or switching to a new goal both create a new navigation token and restart the hold time and navigation deadline. A mid-way switch does not generate NAV_ARRIVED and is not registered by the core as a successful visit; the future frontier adapter should handle "cancelled" separately based on the event records and must not fake a successful visit.

## Records and end reasons

Each non-terminal input produces one `Transition`: `at, old_state, old_phase, event, new_state, new_phase, actions, reason`. This includes phase changes inside EXPLORE and ignored receipts. The batch interface returns the records of that batch, and `machine.history` keeps all records. Events after a terminal state add no actions or records.

The core does not write log files. Actions, Goal, IDs and evidence may contain caller-defined objects; a future log adapter must serialise them itself and cannot assume every hashable ID can be JSON-encoded directly.

`SAVE_RESULT.completed=True` only means the external side has confirmed that all required IDs are registered; it does not mean position accuracy or real recognition accuracy passed evaluation. If exploration is exhausted but IDs are missing, it is always `completed=False`.

Main incomplete reasons: `time_budget`, `exploration_exhausted_incomplete`, `persistent_stagnation`, `unrecoverable_fault`. Recovery limit/timeout, cancellation still failing during recovery, missing registration receipt and strategy errors keep their specific fault reasons: `recovery_limit`, `recovery_timeout`, `unrecoverable_cancel_failure`, `registration_ack_timeout`, `invalid_strategy_decision`, `strategy_exception`.

## Historical implementation notes (for the current confirmation strategy, see version 4 above)

1. "Confirmation succeeded" and "registration accepted" are separated, with a new registration receipt/snapshot; the existing TargetRegister is not called directly. The existing module currently only accepts integer IDs, and `complete` is actually a property, while this core keeps generic IDs; they must be aligned in the adapter layer in future, without silently coercing string IDs.
2. There was no original input event for old-goal validity, so `GOAL_VALIDATED` and `VALIDATE_GOAL` were added. No response or a late response is treated as unable to continue the old goal, and a new goal is selected.
3. Confirmation failures include explicit failure, timeout, recovery after losing sensors during confirmation, and registration rejection. By default the first two failures use a short cooldown, and from the third failure on each failure uses a long cooldown; the count is not reset after the cooldown ends, but required IDs are never permanently abandoned in the run (changed on 2026-11-15; the original implementation stopped confirming after exhaustion). A missing registration receipt makes the result uncertain and leads directly to a bounded termination, to avoid duplicate submissions.
4. Every recovery requires the cancellation barrier and external health recovery. Recovery of normal navigation additionally needs external validation; if the source is CONFIRM, it counts one failure and goes to RESUME; if the source is a sweep, the sweep restarts. After entering recovery because of a cancellation failure, the pending candidate is abandoned, the original goal is handled after recovery, and a new detection is needed to retry.
5. A candidate found during goal selection/sweep also sends an idempotent cancel and STOP. STOP includes stopping sweep/confirmation motion; when a sweep is interrupted by a candidate, after confirmation ends (success, failure, timeout, or recovery during confirmation) one full sweep is re-run directly at the original viewpoint, without asking for goal validity (changed on 2026-11-15; the original implementation let external validity feedback decide, which could drop an unfinished sweep). Both strategies behave the same.
6. Simultaneous events use batch processing and the suppression rules above; ties in priority follow input order. When a sensor fails, registration facts are kept but the completion transition is deferred to the next input.
7. Stagnation is measured with mission-level events; recovery counts accumulate over the whole run (since 2026-11-15, ordinary navigation failures/timeouts no longer enter recovery and are not counted); the number of no-goal results is "first check plus extra rechecks". These are implementation choices of this round, and the default values are not yet experimental conclusions.
8. This round had no ROS node, real Proposed, map navigation validation, vision/TF handling or target registration module integration, and did not modify `frontiers`, `target_register` or `01_planning/work_progress.md`.
9. Sweep failure and sweep timeout (changed on 2026-11-26): in the original implementation there was no dedicated event for a sweep failure; it could only wait for the sweep deadline to expire and enter HALT_RECOVER, then re-sweep at the same viewpoint after recovery. In tf_restamp_02 of tf_comparison_20261126, the Spin at viewpoint (4.88, 1.63) was rejected four times with 703 (collision ahead), entered recovery three times, and terminated with `recovery_limit`. Now `SWEEP_FAILED` is added: the action has ended, so a new goal is selected directly; a sweep timeout first goes through the cancellation barrier and then selects a new goal; neither uses `recovery_limit`, and neither retries at the original viewpoint. The failed viewpoint is already deferred by the selector's visit records, so `failed_goal` is no longer attached to `SELECT_GOAL`. A sweep interrupted by a sensor fault is still re-swept once after recovery; if it is rejected again, a goal is likewise selected directly. Consecutive failures are still bounded by the stagnation timer and the total budget.
10. Sign stops do not count towards stagnation (changed on 2026-12-03): after far confirmations got their own count, a hard-to-confirm sign may need up to 8 stops (4 near, 4 far), each about 10 s. In v3r_blocked_baseline_01, rerun on 12-03, an ELECTRIC sign failed 6 times in a row, taking 69 s of the 120 s no-progress time, and the mission ended at 283 s with `persistent_stagnation`. Now, from entering a sign stop (cancellation purpose align/confirm, or being in CONFIRM, or TURNING not started from a wall) until leaving it, the time is not counted by the stagnation timer; if progress occurs during the stop (such as a registration receipt), the timer counts from that moment. The accumulated time is recorded in `sign_stop_s`. Each stop is still bounded by the confirmation attempt limit, and the whole run is still bounded by the 600 s budget.
