# Implementation provenance and limits

A's world, robot and signs are the user's uploaded branch snapshot. They are kept byte-for-byte.
B's code, tests and documentation in this delivery were drafted with ChatGPT/Codex assistance on 2026-11-13.
Yuxuan and the group should review, understand, run and amend them before claiming project implementation results.
Keep this record for the course Responsible AI statement; do not present generated code or synthetic tests as independently measured experimental results.

Implemented mathematics: differential-drive wheel-increment odometry (classroom motion-model topic),
constant-curvature SE(2) integration, first-order wheel-noise covariance propagation and rigid-body pose composition.
SLAM and navigation are existing libraries. This is not a new SLAM algorithm or a paper reproduction claim.

Primary references consulted for ROS/Gazebo integration:

- Nav2 Jazzy simulation launch source: https://api.nav2.org/nav2-jazzy/html/tb3__simulation__launch_8py_source.html
- Gazebo Harmonic ROS2 integration: https://gazebosim.org/docs/harmonic/ros2_integration/
- Harmonic camera migration, frame and CameraInfo configuration: https://gazebosim.org/docs/harmonic/migrating_gazebo_classic_ros2_packages/
- Gazebo Harmonic release highlights: https://github.com/gazebosim/gz-harmonic/blob/main/highlights.md
- ROS-GZ supported message mappings: https://index.ros.org/p/ros_gz_bridge/
- slam_toolbox online async launch: https://github.com/SteveMacenski/slam_toolbox/blob/ros2/launch/online_async_launch.py
- Camera optical frame specification: https://sdformat.org/spec/1.9/sensor/

Online sources clarify APIs; they do not verify the group's installed package versions or establish that this delivery ran on their machine.
The integration launch is new code, not a copied Nav2 launch file. A's existing package provenance remains in A's original docs.
No third-party detector was added. No target detection accuracy, SLAM accuracy, mission completion rate or strategy improvement was measured here.

## 16 November integration update

ChatGPT/Codex assisted with inspecting the connected repository, scenario configuration,
launch adaptation, telemetry retries/closure, temporary observation markers, tests and
English documentation. A's simulation assets were included unchanged at the recorded
revision. Offline tests were executed; ROS/Gazebo and real detector validation remain
pending. B must review and understand these changes before claiming them in assessment.
No experimental measurements were generated or invented by this update.
