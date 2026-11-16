"""Single-robot integration, using A's world plus measured-wheel odometry.

Do not also run A's start_branch_signs.sh: it starts duplicate simulator/TF nodes.
"""
import os
import json
import subprocess
import tempfile
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, OpaqueFunction, ExecuteProcess,
    IncludeLaunchDescription, SetEnvironmentVariable, RegisterEventHandler)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from g13_localization.integration import prepare_robot,prepare_nav_params,robot_description
from g13_localization.scenarios import load_scenario, file_digest


def start(context):
    cfg = lambda name: LaunchConfiguration(name).perform(context)
    sim = Path(cfg('simulation_dir')).expanduser().resolve()
    for file in ('config/tb3_rgb.sdf.xacro', 'config/tb3_demo.yaml'):
        if not (sim/file).is_file(): raise RuntimeError(f'Missing A simulation asset: {sim/file}')
    local = Path(share('g13_localization'))
    scene = load_scenario(local/'config/scenarios.yaml', cfg('scenario'), sim)
    rviz_file = sim/'config/utm_nav.rviz'
    if cfg('rviz') == 'true' and not rviz_file.is_file():
        raise RuntimeError(f'Missing RViz configuration: {rviz_file}')
    slam_file = Path(cfg('slam_params_file')).expanduser() if cfg('slam_params_file') else local/'config/slam.yaml'
    if not slam_file.is_file():
        raise RuntimeError(f'Missing SLAM parameters: {slam_file}')
    temp = tempfile.TemporaryDirectory(prefix='g13_b_'); work = Path(temp.name)
    prepare_robot(sim/'config/tb3_rgb.sdf.xacro',work/'robot.xacro')
    prepare_nav_params(sim/'config/tb3_demo.yaml',work/'nav.yaml')
    # Sequential expansion before starting gz avoids an empty-world file race.
    subprocess.run(['xacro',str(scene['world']),
                    'headless:=true','-o',str(work/'world.sdf')],check=True)
    subprocess.run(['xacro',str(work/'robot.xacro'),'namespace:=','-o',str(work/'robot.sdf')],check=True)
    run_context = json.dumps({
        'scenario': scene['name'], 'spawn_world_xyz_yaw': scene['spawn'],
        'world_file': str(scene['world'].relative_to(sim)),
        'world_sha256': file_digest(work/'world.sdf'),
        'robot_sha256': file_digest(work/'robot.sdf'),
        'navigation_params_sha256': file_digest(work/'nav.yaml'),
        'slam_params_sha256': file_digest(slam_file),
        'localization_params_sha256': file_digest(local/'config/localization.yaml'),
        'scenarios_sha256': file_digest(local/'config/scenarios.yaml'),
        'required_ids': scene['required_ids'], 'required_classes': scene['required_classes'],
        'clock': 'ROS simulation time', 'navigation': cfg('navigation') == 'true'})
    resource = os.pathsep.join(filter(None,[str(sim/'models'),str(Path(share('nav2_minimal_tb3_sim'))/'models'),
        str(Path(share('nav2_minimal_tb3_sim')).parent),os.environ.get('GZ_SIM_RESOURCE_PATH','')]))
    def cleanup(_):
        temp.cleanup()
        return []
    def include(package,file,args):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(share(package))/'launch'/file)),launch_arguments=args.items())
    actions = [SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',resource),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE','1'),
        SetEnvironmentVariable('LP_NUM_THREADS','2'),
        SetEnvironmentVariable('QT_QPA_PLATFORM','xcb'),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        ExecuteProcess(cmd=['gz','sim','-r','-s',str(work/'world.sdf')],output='screen'),
        Node(package='ros_gz_sim',executable='create',name='spawn_robot',output='screen',
            arguments=['-world','default','-name','turtlebot3_waffle','-file',str(work/'robot.sdf'),
                       '-x',str(scene['spawn'][0]),'-y',str(scene['spawn'][1]),
                       '-z',str(scene['spawn'][2]),'-Y',str(scene['spawn'][3])]),
        Node(package='ros_gz_bridge',executable='parameter_bridge',name='g13_bridge',
            parameters=[{'config_file':str(local/'config/bridge.yaml'),'use_sim_time':True}],output='screen'),
        Node(package='robot_state_publisher',executable='robot_state_publisher',name='robot_state_publisher',
            parameters=[{'robot_description':robot_description(),'use_sim_time':True}],output='screen'),
        Node(package='g13_localization',executable='wheel_odometry',name='wheel_odometry',
            parameters=[str(local/'config/localization.yaml')],output='screen'),
        Node(package='g13_localization',executable='target_mapper',name='target_mapper',
            parameters=[str(local/'config/localization.yaml'),
                        {'required_ids': scene['required_ids'], 'required_classes': scene['required_classes']}],output='screen'),
        include('slam_toolbox','online_async_launch.py',{'use_sim_time':'true',
            'autostart':'true','use_lifecycle_manager':'false','slam_params_file':str(slam_file)})]
    if cfg('navigation').lower() == 'true':
        actions.append(include('nav2_bringup','navigation_launch.py',{'use_sim_time':'true',
            'autostart':'true','use_composition':'False','params_file':str(work/'nav.yaml')}))
    if cfg('rviz').lower() == 'true':
        actions.append(Node(package='rviz2',executable='rviz2',arguments=['-d',str(sim/'config/utm_nav.rviz')],
            parameters=[{'use_sim_time':True}],output='screen'))
    if cfg('observation_markers').lower() == 'true':
        actions.append(Node(package='g13_localization', executable='observation_markers',
            name='observation_markers', parameters=[{'use_sim_time': True,
                'required_ids': scene['required_ids'], 'required_classes': scene['required_classes']}], output='screen'))
    if cfg('record').lower() == 'true':
        actions.append(Node(package='g13_localization',executable='trace_recorder',name='trace_recorder',
            parameters=[{'use_sim_time':True,'run_id':cfg('run_id'),'output_root':cfg('output_root'),'run_context':run_context}],output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('simulation_dir',description='Absolute path to members/sheng_lin/simulation'),
        DeclareLaunchArgument('scenario',default_value='branch',choices=['branch','loop','blocked']),
        DeclareLaunchArgument('slam_params_file',default_value='',description='Optional shared SLAM YAML for A/B/C comparison'),
        DeclareLaunchArgument('observation_markers',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('navigation',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('rviz',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('record',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('run_id',default_value=''),
        DeclareLaunchArgument('output_root',default_value='results'),
        OpaqueFunction(function=start)])
