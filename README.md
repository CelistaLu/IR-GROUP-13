# Group 13 Robotics Final Project

Autonomous Equipment Sign Search and Mapping with Goal Reassessment.

**Status: development scaffold, not a working robot mission.** This repository provides
ROS 2 package layouts, message contracts, build checks, experiment planning and log
validation. Perception, custom wheel odometry, exploration, SLAM/Nav2 integration and
Gazebo worlds still need implementation and testing by the team. No results are claimed.

The robot searches an unknown underground maintenance facility for designated signs,
confirms their IDs and records estimated map positions. We compare persistent frontier
goals with periodic goal reassessment under the same perception and navigation rules.

## Team ownership

| Member | Primary package / area | First deliverable |
|---|---|---|
| A Sheng Lin | `g13_perception`, Nav2 configuration in `g13_bringup` | Detect one ArUco sign from a saved image; publish timestamped camera-relative pose |
| B Yuxuan Lu | `g13_localization` | Measured-wheel odometry and TF; map-coordinate conversion |
| C Yutian Wu | `g13_exploration` | Baseline mission state machine tested with mock observations |
| D Zhengpeng Ren | `g13_bringup`, `g13_evaluation` | Small Gazebo world and sensors; reproducible runs and log validation |

Everyone tests their own module and reviews another member's work. D coordinates
integration tests; all four share formal experiments. See [the Chinese start guide](docs/START_HERE_CN.md).

## Quick checks without ROS

From the repository root, using Python 3.10 or newer:

```bash
python3 scripts/check_scaffold.py
python3 -m unittest discover -s tests -v
python3 scripts/experiment_tools.py plan --out /tmp/group13-plan.csv
```

These commands validate the scaffold and generate the planned 36-run manifest.
They do not run Gazebo, execute an exploration strategy or generate experiment results.

## Build on Ubuntu 24.04 with ROS 2 Jazzy

ROS 2 Jazzy must already be installed. Use your Ubuntu VM, not macOS Python.
From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep
# Run sudo rosdep init once only if rosdep has never been initialized.
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
colcon build --symlink-install
source install/setup.bash
ros2 launch g13_bringup scaffold_check.launch.py
```

The last command checks that custom message types can be imported and instantiated.
It exits after printing `Interface imports OK`; it does not launch or move a robot.
Gazebo Harmonic, slam_toolbox, Nav2 and the bridge must be integrated separately;
their configuration is deliberately not invented before the robot model is chosen.

## Before the first mission

1. D chooses the existing robot, provides wheel feedback, scan, image, CameraInfo and `/clock`.
2. A/B agree camera geometry, marker dictionary/size and TF axes.
3. B implements wheel odometry; simulator odometry must not duplicate `odom -> base_link`.
4. C implements Baseline, confirmation, target records and bounded stopping/recovery.
5. A/B/C/D integrate one sign in a small map, then add reassessment and three-sign trials.

See [interfaces](docs/INTERFACES.md), [testing](docs/TESTING.md),
[experiments](docs/EXPERIMENTS.md) and [task checklist](docs/TASKS.md).
`mission.example.json` is an uncalibrated template: null fields must be agreed and
filled before mission execution. It is not a ready-to-run launch configuration.

## Collaboration and delivery

Use short feature branches and pull requests. Record commands and evidence in each PR;
do not claim skeleton code as completed functionality. Keep large bags/videos outside
Git and record their locations/checksums. Final code must be accessible to the assessors
on GitHub. A public repository is not required by this scaffold.

The ROS packaging conventions follow the official
[Python package tutorial](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Creating-Your-First-ROS2-Package.html)
and [custom interface tutorial](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Custom-ROS2-Interfaces.html).
Research references and AI assistance records are in `docs/REFERENCES.md` and `docs/AI_USE.md`.
