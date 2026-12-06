# Interface form (for A and B)

To be filled in by: A (camera recognition, Nav2 integration), B (odometry, SLAM/TF, target map coordinates)
Initiated by: C (exploration, mission state machine, target registration)

## What this form is for

My mission state machine needs to receive your data before it can actually find signs in the simulation. Please fill in "Your answer" in each row.
If you have not decided yet, you can write "TBD", but please try to give an estimated time by which it can be settled.

## Part 1: Shared conventions (for both A and B)

| No. | Question | Your answer |
| --- | --- | --- |
| 1.1 | Which kind of sign is used? The simulation currently has ELECTRIC / VALVE / EXIT picture signs, while the proposal says ArUco | |
| 1.2 | Is the sign ID an integer or text? | |
| 1.3 | Who provides the list of IDs to find in each mission, and how is it given to me? | |
| 1.4 | Which clock is used for time? | |
| 1.5 | Coordinate frame names | |
| 1.6 | Which data flow? (a) A sends detections to B, B computes the map coordinates and sends them to C, C only listens to B; (b) A and B each send to C, and C pairs them itself | |

## Part 2: A → C sign detections

I need to know "which sign the camera sees right now" to decide whether to stop and confirm.

| No. | Question | Your answer |
| --- | --- | --- |
| 2.1 | Topic name | |
| 2.2 | Message type and fields | |
| 2.3 | Publishing rate | |
| 2.4 | While a sign is in view, please **report it in every frame**, not just once when it is first seen. Reason: my state machine discards incoming detections while confirming other signs or waiting for recovery, so if a sign is reported only once it may never be found again. Please confirm whether this is possible; if not, please explain why | |
| 2.5 | What is sent when no sign is seen? | |
| 2.6 | What is the criterion for a "valid detection"? For example, maximum distance and maximum tilt angle | |
| 2.7 | How are several signs seen in the same frame reported? | |
| 2.8 | The camera's horizontal field of view and maximum reliable recognition distance | |

## Part 3: A ↔ C navigation and motion control

| No. | Question | Your answer |
| --- | --- | --- |
| 3.1 | What is used to send navigation goals? | |
| 3.2 | What is used to check whether a path is reachable? | |
| 3.3 | After navigation is cancelled, what counts as "the robot has really stopped"? | |
| 3.4 | Who performs the rotating sweep after arriving at a viewpoint? | |
| 3.5 | What does the robot need to do while confirming a sign? Just stay still, or turn slightly to face the sign? | |
| 3.6 | Apart from Nav2, does any other program send velocity commands to the robot? | |

## Part 4: B → C map coordinates of signs

I need "the position of this sign on the map" to register it.

| No. | Question | Your answer |
| --- | --- | --- |
| 4.1 | Topic name | |
| 4.2 | Message type and fields | |
| 4.3 | Is a coordinate computed for every detection, or is an average given after several detections have accumulated? | |
| 4.4 | Under what conditions is a coordinate transform invalid? | |
| 4.5 | Roughly how long is the delay from capturing the image to my receiving the coordinate? | |
| 4.6 | Is the registered position the centre point of the sign? | |

## Part 5: B → C map, pose and health status

| No. | Question | Your answer |
| --- | --- | --- |
| 5.1 | Map topic | |
| 5.2 | After switching to your own odometry, who publishes the `odom` to `base_footprint` TF? Is the topic name still `/odom`? | |
| 5.3 | When can your own odometry replace the one built into the simulation? | |
| 5.4 | Will the slam_toolbox parameters keep the current settings? | |
| 5.5 | How long without an update counts as "stale"? | |
| 5.6 | What data do you need from me for trajectory evaluation? | |

## Part 6: What I will provide to you

For reference; please add below if you need anything else.

- State change records: time, previous state, event, new state, reason.
- A current-state topic, e.g. exploring, sweeping, confirming. A can use it to know when the robot is in the confirmation phase.
- Registration results: sign ID, map coordinates, first confirmation time, number of valid detections.
- Mission termination reason.

Other data you need from me:

## Part 7: Other

Questions you want to add, concerns, or changes you need me to make:
