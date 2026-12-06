# Notes on this round's TF fix configuration

Configuration file: frontier_nav_tf.yaml.

It merges A's tb3_wsl.yaml with mapper_params_online_sync.yaml from the local slam_toolbox 2.8.5. The Nav2 parameters are unchanged. SLAM changes:
- restamp_tf: true
- transform_timeout: 2.0

The original sync SLAM configuration had restamp_tf=false and transform_timeout=0.2. The interval of the 5 Hz laser is also 0.2 s, so this left no margin for processing/transport jitter. A first trial with only restamp_tf enabled still failed; in a separate recording, the odom→base timestamp was ahead of map→odom by up to 1.474 s. The final 2 s value is a timing-coverage margin for test runs on this machine, not a generally optimal parameter.

The official slam_toolbox implementation uses restamp_tf to choose whether the TF timestamp is the current ROS time or the scan time, and then adds transform_timeout. It keeps the latest map→odom estimate and does not predict future robot motion. This configuration does not disable TF validation and does not add a second TF publisher. Delays in map corrections may affect localization, so accuracy must also be validated against Gazebo ground truth.

Source references:
https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/slam_toolbox_common.cpp
https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_mppi_controller/src/path_handler.cpp

The launch entry points start_test_scene.sh and start_branch_wsl.sh use this configuration; scenes that are already running will not change automatically and need to be relaunched for it to take effect.

For the actual results see ../05_validation/results/tf_fix_validation.md.
