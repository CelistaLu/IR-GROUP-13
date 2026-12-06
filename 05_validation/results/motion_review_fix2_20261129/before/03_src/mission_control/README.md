# mission_control: Pure-Python Mission State Machine

This directory implements a deterministic `event → new state, action list, transition record` core. There is no ROS, file I/O, system clock, map computation or ground-truth input. Actions are only data and must be executed by a future external executor. All current tests use simulated events and do not mean that ROS integration or robot tests succeeded.

Baseline and the future Proposed use the same `MissionMachine`. The only strategy entry point is `strategy.reassess(context)` while navigating. This round implements Baseline; the `FakeStrategy` in the tests only returns predefined goals and is not the Proposed algorithm.

## Files and tests

| File | Purpose |
| --- | --- |
| `state_machine.py` | States, events, actions, central configuration, state machine and transition records |
| `strategies.py` | `Goal`, strategy context, `Decision`, strategy protocol and Baseline |
| `test_state_machine.py` | `unittest` simulated-event tests, including a fake strategy |

Run from the project root; there are no third-party dependencies:

```powershell
python -B -m unittest discover -s C_Exploration_Mission/03_src/mission_control -p "test_*.py" -v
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
| `START_CONFIRM` | `target_id, deadline`; run a bounded confirmation |
| `SUBMIT_REGISTRATION` | `target_id, evidence`; submit registration and reply accepted/rejected |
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
| CONFIRM | Confirmation succeeded | RESUME; submit registration, STOP, request old-goal validity |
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

All deadlines and counts are in the frozen `Config`; experiment configurations can be created with `Config(...)` or `dataclasses.replace`. The values are implementation defaults and have not yet been frozen through a ROS pilot experiment.

| Field | Default | Meaning |
| --- | --- | --- |
| `mission_budget_s` | 600 | Total budget counted from start_time |
| `navigation_timeout_s` | 60 | Deadline for each navigation request |
| `cancel_timeout_s` | 5 | Time to wait for cancellation to finish |
| `sweep_timeout_s` | 15 | Limit for each sweep; after a timeout, cancel and select a new goal |
| `confirmation_timeout_s` | 10 | Confirmation limit counted from the end of cancellation |
| `confirmation_retries` | 2 | Extra attempts after the first failure that still use the short cooldown; once accumulated failures reach 1 + this value, the long cooldown is used |
| `confirmation_cooldown_s` | 10 | Short cooldown for that ID after the first few confirmation failures |
| `confirmation_long_cooldown_s` | 60 | Long cooldown for each failure after accumulated failures reach the limit; the ID is never abandoned permanently |
| `recovery_limit` | 3 | Maximum number of recovery cycles allowed over the whole run; ordinary navigation failures/timeouts are not counted |
| `recovery_timeout_s` | 20 | Total time limit for each recovery cycle |
| `goal_validation_timeout_s` | 5 | Limit for waiting for old-goal validity |
| `registration_timeout_s` | 5 | Limit for waiting for a registration receipt |
| `selection_timeout_s` | 10 | Limit for waiting for one goal-selection result |
| `no_goal_rechecks` | 3 | Extra rechecks after the first NO_GOAL; at most 4 no-goal results in total |
| `no_goal_recheck_interval_s` | 2 | Interval to wait before rechecking after no goal |
| `stagnation_timeout_s` | 120 | Limit without mission-level progress |
| `minimum_hold_s` | 5 | Earliest time after each navigation start at which reassessment is allowed |
| `reassess_interval_s` | 1 | Minimum interval between strategy calls |

The three count fields may be 0; all other deadlines must be positive finite numbers. A successful recovery does not clear the whole-run recovery count. A retry is not an automatic repeated confirmation: a candidate for that ID must be received again after the cooldown expires. The failure count is never reset, but required IDs are never abandoned permanently: once accumulated failures reach `1 + confirmation_retries`, each failure uses the long cooldown, and the ID can still be confirmed again after the cooldown ends. Registered IDs, IDs awaiting a registration receipt, IDs in cooldown and non-mission IDs never start a confirmation.

"Progress" here uses a conservative mission-level definition: system ready, navigation arrival, sweep completion and an accepted registration receipt update the timer; a sweep failure does not count as progress; switching goals, retries and sending navigation do not reset the stagnation timer. The core has no distance- or odometry-based progress judgement; progress events can be defined separately in the future.

## Strategy boundary

`ReassessmentContext(now, goal, goal_started_at, data)` is only created during normal NAVIGATING when no cancellation is pending. CONFIRM, VIEWPOINT_SWEEP, RESUME, INIT, HALT_RECOVER and SELECTING never call the strategy.

`BaselineStrategy.reassess` always returns `Decision.hold()`. Other strategies may return `Decision.switch(Goal(...))`. A goal ID equal to the current one is treated as holding. The fake strategy is only used to verify the cancellation handover and does not judge information gain or reachability; the future Proposed should implement its computation behind this interface, with online data supplied externally, and both strategies share the frontiers. A strategy exception or illegal return value stops the run and saves a fault result.

Resuming an old goal or switching to a new goal both create a new navigation token and restart the hold time and navigation deadline. A mid-way switch does not generate NAV_ARRIVED and is not registered by the core as a successful visit; the future frontier adapter should handle "cancelled" separately from the event records and must not fake a successful visit.

## Records and end reasons

Each non-terminal input produces one `Transition`: `at, old_state, old_phase, event, new_state, new_phase, actions, reason`. This includes phase changes inside EXPLORE and ignored receipts. The batch interface returns the records of that batch, and `machine.history` keeps all records. Events after a terminal state add no actions or records.

The core does not write log files. Actions, Goal, IDs and evidence may contain caller-defined objects; a future log adapter must serialise them itself and cannot assume every hashable ID can be JSON-encoded directly.

`SAVE_RESULT.completed=True` only means the external side has confirmed that all required IDs are registered; it does not mean position accuracy or real recognition accuracy passed evaluation. If exploration is exhausted but IDs are missing, it is always `completed=False`.

Main incomplete reasons: `time_budget`, `exploration_exhausted_incomplete`, `persistent_stagnation`, `unrecoverable_fault`. Recovery limit/timeout, cancellation still failing during recovery, missing registration receipt and strategy errors keep their specific fault reasons: `recovery_limit`, `recovery_timeout`, `unrecoverable_cancel_failure`, `registration_ack_timeout`, `invalid_strategy_decision`, `strategy_exception`.

## Conventions explicitly adopted in this round and items pending integration

1. "Confirmation succeeded" and "registration accepted" are separated, with a new registration receipt/snapshot; the existing TargetRegister is not called directly. The existing module currently only accepts integer IDs, and `complete` is actually a property, while this core keeps generic IDs; they must be aligned in the adapter layer in future, without silently coercing string IDs.
2. There was no original input event for old-goal validity, so `GOAL_VALIDATED` and `VALIDATE_GOAL` were added. No response or a late response is treated as unable to continue the old goal, and a new goal is selected.
3. Confirmation failures include explicit failure, timeout, recovery after losing sensors during confirmation, and registration rejection. By default the first two failures use a short cooldown, and from the third failure on each failure uses a long cooldown; the count is not reset after the cooldown ends, but required IDs are never permanently abandoned in the run (changed on 2026-11-15; the original implementation stopped confirming after exhaustion). A missing registration receipt makes the result uncertain and leads directly to a bounded termination, to avoid duplicate submissions.
4. Every recovery requires the cancellation barrier and external health recovery. Recovery of normal navigation additionally needs external validation; if the source is CONFIRM, it counts one failure and goes to RESUME; if the source is a sweep, the sweep restarts. After entering recovery because of a cancellation failure, the pending candidate is abandoned, the original goal is handled after recovery, and a new detection is needed to retry.
5. A candidate found during goal selection/sweep also sends an idempotent cancel and STOP. STOP includes stopping sweep/confirmation motion; when a sweep is interrupted by a candidate, after confirmation ends (success, failure, timeout, or recovery during confirmation) one full sweep is re-run directly at the original viewpoint, without asking for goal validity (changed on 2026-11-15; the original implementation let external validity feedback decide, which could drop an unfinished sweep). Both strategies behave the same.
6. Simultaneous events use batch processing and the suppression rules above; ties in priority follow input order. When a sensor fails, registration facts are kept but the completion transition is deferred to the next input.
7. Stagnation is measured with mission-level events; recovery counts accumulate over the whole run (since 2026-11-15, ordinary navigation failures/timeouts no longer enter recovery and are not counted); the number of no-goal results is "first check plus extra rechecks". These are implementation choices of this round, and the default values are not yet experimental conclusions.
8. This round had no ROS node, real Proposed, map navigation validation, vision/TF handling or target registration module integration, and did not modify `frontiers`, `target_register` or `01_planning/work_progress.md`.
9. Sweep failure and sweep timeout (changed on 2026-11-26): in the original implementation there was no dedicated event for a sweep failure; it could only wait for the sweep deadline to expire and enter HALT_RECOVER, then re-sweep at the same viewpoint after recovery. In tf_restamp_02 of tf_comparison_20261126, the Spin at viewpoint (4.88, 1.63) was rejected four times with 703 (collision ahead), entered recovery three times, and terminated with `recovery_limit`. Now `SWEEP_FAILED` is added: the action has ended, so a new goal is selected directly; a sweep timeout first goes through the cancellation barrier and then selects a new goal; neither uses `recovery_limit`, and neither retries at the original viewpoint. The failed viewpoint is already deferred by the selector's visit records, so `failed_goal` is no longer attached to `SELECT_GOAL`. A sweep interrupted by a sensor fault is still re-swept once after recovery; if it is rejected again, a goal is likewise selected directly. Consecutive failures are still bounded by the stagnation timer and the total budget.
