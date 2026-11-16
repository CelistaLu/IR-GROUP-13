# References and development record

## AI assistance disclosure

ChatGPT/Codex assisted with B's implementation, tests and documentation:

- **13 November 2026:** drafting localisation code, tests and documentation.
- **16 November 2026:** repository inspection, three-scene configuration, launch
  adaptation, telemetry retries and closure, temporary observation markers,
  tests, batch simulation-check scripts, CI configuration and English documentation.

A's simulation assets were included unchanged at the revisions recorded in the
README. The runtime observations reported there came from Yuxuan's VM session;
the 56-test result came from the offline test run. New ROS/Gazebo checks and real
detector evaluation are pending. This file records assistance for the course's
required disclosure; measured results are documented separately with test evidence.

## Implementation and references

Implemented mathematics: differential-drive wheel-increment odometry (classroom motion-model topic),
constant-curvature SE(2) integration, first-order wheel-noise covariance propagation and rigid-body pose composition.
SLAM uses slam_toolbox; navigation uses Nav2.

Primary references consulted for ROS/Gazebo integration:

- Nav2 Jazzy simulation launch source: https://api.nav2.org/nav2-jazzy/html/tb3__simulation__launch_8py_source.html
- Gazebo Harmonic ROS2 integration: https://gazebosim.org/docs/harmonic/ros2_integration/
- Harmonic camera migration, frame and CameraInfo configuration: https://gazebosim.org/docs/harmonic/migrating_gazebo_classic_ros2_packages/
- Gazebo Harmonic release highlights: https://github.com/gazebosim/gz-harmonic/blob/main/highlights.md
- ROS-GZ supported message mappings: https://index.ros.org/p/ros_gz_bridge/
- slam_toolbox online async launch: https://github.com/SteveMacenski/slam_toolbox/blob/ros2/launch/online_async_launch.py
- Camera optical frame specification: https://sdformat.org/spec/1.9/sensor/

The integration launch was written for this project. A's asset provenance is documented
in A's original files. Validation status and remaining runtime checks are recorded in
README.md and THREE_MAP_INTEGRATION.md.
