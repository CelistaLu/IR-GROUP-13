from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = str(Path(get_package_share_directory("g13_mission")) / "config/mission.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default),
        DeclareLaunchArgument("scene", default_value="branch"),
        DeclareLaunchArgument("run_id"),
        DeclareLaunchArgument("output_root", default_value="results"),
        DeclareLaunchArgument("slam_params_file", default_value=""),
        Node(package="g13_mission", executable="mission_node", name="g13_mission",
             output="screen", parameters=[LaunchConfiguration("params_file"),
              {"use_sim_time": True, "scene": LaunchConfiguration("scene"),
               "run_id": LaunchConfiguration("run_id"), "output_root": LaunchConfiguration("output_root"),
               "slam_params_file": LaunchConfiguration("slam_params_file")}]),
    ])
