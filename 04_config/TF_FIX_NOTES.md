# TF Fix Configuration Notes for This Round

Configuration file: frontier_nav_tf.yaml.

It merges A's tb3_wsl.yaml with mapper_params_online_sync.yaml from this machine's slam_toolbox 2.8.5. The Nav2 parameters are unchanged. SLAM changes:
- restamp_tf: true
- transform_timeout: 2.0

The original sync SLAM configuration had restamp_tf=false and transform_timeout=0.2. The interval of the 5 Hz laser is also 0.2 seconds, so there was not enough margin for processing/transport jitter. The first trial with only restamp_tf enabled still failed; in an independent recording, the odom→base timestamp was up to 1.474 seconds ahead of map→odom. The final 2-second value is a timing margin for trial runs on this machine, not a generally optimal parameter.

In the official slam_toolbox implementation, restamp_tf controls whether the TF timestamp uses the current ROS time or the scan time, to which transform_timeout is then added. It maintains the latest map→odom estimate and does not predict future robot motion. This configuration does not disable TF validation and does not add a second TF publisher. Delays in map corrections may affect localisation, so accuracy must also be validated against Gazebo ground truth.

Source references:
https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/slam_toolbox_common.cpp
https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_mppi_controller/src/path_handler.cpp

The submission uses this configuration in the [branch scene launcher](../03_src/frontiers/start_test_scene.sh) and [loop layout launcher](../03_src/frontiers/start_layout_test.sh). Restart the scene to load changes.

The [TF validation report](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/tf_fix_validation.md) records the original results.
