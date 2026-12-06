# UTM simulation quick start (2026-11-05)

From the submission repository root in an Ubuntu terminal, run the UTM baseline.

```bash
cd 06_experiments/mission_integration_20261124/members/sheng_lin/simulation
bash scripts/start_sim.sh
```

Wait for Navigation and Localization to show active. Select Nav2 Goal (G), then click and drag in free space to set position and heading. Feedback becomes reached on success. Cancel stops a goal.

Gazebo runs physics and sensors in the background; RViz is the interactive view. AMCL starts automatically at (-2,-0.5,0) on the supplied map. This is a demo baseline; SLAM and the project world remain future work.

To stop, close RViz and choose Close without Saving. Wait up to 20 seconds for the launcher to finish. Gazebo may need automatic termination during shutdown; wait before restarting. Then shut Ubuntu down normally.

Tested settings: UTM 5.0.8, Apple Core OpenGL backend, virtio-gpu-gl-pci, Ubuntu Xorg. The script uses software rendering, OGRE 1 sensors, separate Nav2 processes and RViz at 10 FPS. Performance on larger worlds is untested.

tb3_software.sdf.xacro is derived from nav2_minimal_tb3_sim/worlds/tb3_sandbox.sdf.xacro; only its sensor render engine changes. utm_nav.rviz is adapted from nav2_bringup/rviz/nav2_default_view.rviz.
