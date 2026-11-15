# Localization integration validation — 14 November 2026

A/B integration checks performed on Ubuntu 24.04 / ROS 2 Jazzy. This is a preliminary validation run, not a complete autonomous inspection or strategy-comparison experiment.

## Results and evidence

- [English report](report_en.md)
- [HTML report](report_en.html) — download with the figures directory to view locally
- [Test matrix](test_matrix.csv)
- [Issue register](issue_register.csv)
- [Follow-up test plan](followup_test_plan.md)
- [Reproduction notes](reproduction_notes.md)
- [Computed metrics](metrics.json)
- [Chinese work summary](01_TASK_SUMMARY_CN.md)
- [Raw evidence](evidence/)

39 offline tests and 2 synthetic ROS tests passed. A short reachable goal, repeated goal, outside-map goal and post-failure reachable goal produced the expected action results. Actual travel was approximately 0.320 m. Real-sign deduplication, mission timeout, measured stop-dwell acceptance and full mission evaluation remain unverified.

The upstream A/B implementation belongs to its original authors. This directory contributes test results, analysis, findings and proposed follow-up cases; it does not replace their source directories.
