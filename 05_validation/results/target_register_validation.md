# Validation record of the target registration module

Date: 2026-10-31
Environment: local Python, standard library unittest; no ROS or sensor dependencies.

Result: all 9 automated tests passed. They cover the initial state, valid registration, rejection of invalid evidence, keeping the first record for a duplicate ID, not accumulating duplicate evidence summaries, reconfirmation after failure, checking the complete target set, configuration validation and JSON saving. The invalid-evidence test contains 11 sub-scenarios.

Result of the 7-step simulated mission: too few detections rejected → invalid transform rejected → ID 7 registered → ID 7 deduplicated → ID 99 rejected → ID 3 registered → ID 12 registered. Final progress 3/3, runtime_complete=true.
Output: simulated_target_records.json (simulated data, not real experimental results).

In the first sandbox run, 8 tests passed and the JSON test failed because of permissions on the system temporary directory; after permission was granted to rerun outside the sandbox, all 9 tests and the demo passed.

Limitations: ROS integration, real detection, TF time matching and map position accuracy have not been validated yet. Detection counts and transform validity are provided by a simulated upstream.
