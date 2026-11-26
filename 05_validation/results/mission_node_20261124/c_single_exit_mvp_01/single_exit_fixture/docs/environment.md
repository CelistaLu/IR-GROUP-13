> Historical record: use [current UTM instructions](utm_simulation.md). The old launch below caused graphics freezes.

# Development Environment and Validation Record

## Environment
- Virtual machine: UTM / QEMU / ARM64
- Operating system: Ubuntu 24.04
- Memory: 8 GB
- CPU: 4 cores
- Virtual disk: 80 GB
- ROS 2 distribution: Jazzy
- Gazebo version: Harmonic
- Virtual graphics device: virtio-gpu-gl-pci

## Verified Demo Launch Command

Run the following commands in an Ubuntu terminal:

```bash
source /opt/ros/jazzy/setup.bash
QT_QPA_PLATFORM=xcb LIBGL_DRI3_DISABLE=1 ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False
```

## Initial Pose
AMCL requires an initial pose before navigation.
Use 2D Pose Estimate in RViz to set the position and heading promptly during startup.
Missing the initial pose can cause navigation startup to time out.
The successful test initialized the pose during startup at x=-2.0 m, y=-0.5 m, yaw=0 rad.

## Validation Results
- Gazebo world loaded successfully.
- Navigation and Localization: active.
- RViz Global Status: OK.
- Goal: x=-2.0 m, y=0.0 m.
- Final status: SUCCEEDED, error_code=0.
- Reported duration: approximately 46 seconds.
- Recovery count: 5.

## Outstanding Issues
- Investigate slow navigation and frequent recovery actions.
- Verify repeatable startup and navigation to multiple goals.
- SLAM and the project-specific world have not yet been validated.
