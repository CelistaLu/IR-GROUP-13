# 本轮 TF 修复配置说明

配置文件：frontier_nav_tf.yaml。

它合并 A 的 tb3_wsl.yaml 与本机 slam_toolbox 2.8.5 的 mapper_params_online_sync.yaml。Nav2 参数保持不变。SLAM 修改项：
- restamp_tf: true
- transform_timeout: 2.0

原始 sync SLAM 配置 restamp_tf=false、transform_timeout=0.2。5 Hz 激光的间隔也是0.2秒，因此没有给处理/传输抖动留足余量。仅启用 restamp_tf 的首次试验仍失败；独立记录中 odom→base 的时间戳最多超过 map→odom 1.474秒。最终2秒参数是针对本机试运行的时间覆盖余量，不是通用的最优参数。

slam_toolbox 的官方实现用 restamp_tf 控制 TF 时间戳采用当前 ROS 时间或扫描时间，再加 transform_timeout。它维持最近的 map→odom 估计，不预测未来机器人运动。此配置不禁用 TF 校验，也没有添加第二个 TF 发布器。地图修正延迟可能影响定位，所以必须同时对照 Gazebo 真值验证精度。

源码依据：
https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/slam_toolbox_common.cpp
https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_mppi_controller/src/path_handler.cpp

启动入口 start_test_scene.sh 和 start_branch_wsl.sh 使用本配置；已经运行的旧场景不会自动变化，需要下次重新启动才能生效。

实际结果见 ../05_validation/results/tf_fix_validation.md。
