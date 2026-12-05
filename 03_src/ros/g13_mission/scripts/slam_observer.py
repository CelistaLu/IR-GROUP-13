"""Read-only observer for online SLAM diagnostics. Run in the simulator's ROS domain."""
import argparse
from collections import Counter
import json
from pathlib import Path
import time
import math


LOOP_DEFAULTS = {
    'loop_search_maximum_distance': 3.0,
    'loop_search_space_dimension': 8.0,
    'loop_match_minimum_response_coarse': .35,
    'loop_match_minimum_response_fine': .45,
    'loop_match_minimum_chain_size': 10,
}


def write_json(path, value):
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
    tmp.replace(path)


def count_graph(markers):
    # slam_toolbox's graph_visualization uses individual spheres for vertices.
    return len({(m.ns, m.id) for m in markers if m.action == 0 and m.type == 2})


def read_all_parameters(names, get, convert):
    values, unset = {}, []
    for name in sorted(names):
        result = get(name)
        if not result or result[0].type == 0:
            unset.append(name)
        else:
            value = convert(result[0])
            values[name] = list(value) if isinstance(value, bytes) else value
    return values, unset


def effective_settings(result, expected):
    keys = set(LOOP_DEFAULTS) | {'minimum_travel_distance', 'minimum_travel_heading'}
    differences = {k: {'expected': v, 'actual': result.get(k)} for k, v in expected.items()
                   if result.get(k) != v}
    return {k: v for k, v in differences.items() if k in keys}, differences


def wait_for_map(received, spin, deadline):
    # SLAM lazily declares the laser-range parameters when its first scan registers.
    while not received() and time.monotonic() < deadline:
        spin()
    if not received():
        raise RuntimeError('active SLAM did not publish a map')


def observe(logs, probe, expected_file=None, save_prefix=True):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter, parameter_value_to_python
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from lifecycle_msgs.msg import State, Transition
    from lifecycle_msgs.srv import GetState, ChangeState
    from rcl_interfaces.srv import ListParameters, GetParameters
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import OccupancyGrid
    from visualization_msgs.msg import MarkerArray
    import yaml

    rclpy.init()
    node = Node('c_slam_observer', parameter_overrides=[Parameter('use_sim_time', value=True)])
    state = node.create_client(GetState, '/slam_toolbox/get_state')
    listing = node.create_client(ListParameters, '/slam_toolbox/list_parameters')
    getter = node.create_client(GetParameters, '/slam_toolbox/get_parameters')
    def call(client, request, timeout=5.):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('unavailable: ' + client.srv_name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError('timed out: ' + client.srv_name)
        return future.result()

    status = {'pose_graph_nodes': None, 'method': 'unique ADD SPHERE namespace and id',
              'first_scan_sim_s': None, 'last_scan_sim_s': None, 'scans_received': 0,
              'clock_backsteps': 0, 'graph_messages': 0, 'lifecycle_observations': [],
              'probe_activation_fallback': None}
    previous_sim = None
    last_clock_sample = -float('inf')
    started_wall = time.time()
    map_status = {'received': False}
    def map_received(msg):
        map_status['received'] = True
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if 'first_map_sim_s' not in status:
            status['first_map_sim_s'] = stamp
        if probe or not save_prefix or time.time()-started_wall > 145.:
            return
        import numpy as np
        prefix = logs/'slam_map_prefix'
        prefix.mkdir(exist_ok=True)
        wall = time.time()
        filename = f'{wall:.9f}.npz'
        origin = msg.info.origin
        q = origin.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        grid = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        np.savez_compressed(prefix/filename, grid=grid, resolution=msg.info.resolution,
                            origin=[origin.position.x, origin.position.y, yaw])
        index = prefix/'series.csv'
        new = not index.exists()
        with index.open('a') as stream:
            if new:
                stream.write('wall_s,sim_s,file\n')
            stream.write(f'{wall:.9f},{stamp:.9f},{filename}\n')
    def clock(msg):
        nonlocal previous_sim, last_clock_sample
        sim = msg.clock.sec + msg.clock.nanosec / 1e9
        if previous_sim is not None and sim < previous_sim:
            status['clock_backsteps'] += 1
        previous_sim = sim
        wall = time.time()
        if wall - last_clock_sample >= .2:
            clocks.write(f'{wall:.9f},{sim:.9f}\n')
            last_clock_sample = wall
    def scan(msg):
        sim = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if status['first_scan_sim_s'] is None:
            status['first_scan_sim_s'] = sim
        status['last_scan_sim_s'] = sim
        status['scans_received'] += 1
    def graph(msg):
        nodes = count_graph(msg.markers)
        status['graph_messages'] += 1
        status['marker_shapes'] = dict(Counter(f'{m.ns}/{m.type}/{m.action}' for m in msg.markers))
        if nodes:
            status['pose_graph_nodes'] = nodes
            status['graph_wall_s'] = time.time()
            status['graph_sim_s'] = node.get_clock().now().nanoseconds / 1e9
            graph_counts.write(f"{status['graph_wall_s']:.9f},{status['graph_sim_s']:.9f},{nodes}\n")

    with (logs/'slam_clock_samples.csv').open('x', buffering=1) as clocks, \
            (logs/'slam_graph_counts.csv').open('x', buffering=1) as graph_counts:
        clocks.write('wall_s,sim_s\n')
        graph_counts.write('wall_s,sim_s,nodes\n')
        node.create_subscription(Clock, '/clock', clock, qos_profile_sensor_data)
        node.create_subscription(LaserScan, '/scan', scan, qos_profile_sensor_data)
        node.create_subscription(MarkerArray, '/slam_toolbox/graph_visualization', graph, qos_profile_sensor_data)
        node.create_subscription(OccupancyGrid, '/map', map_received,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        deadline = time.monotonic() + 100.
        try:
            inactive_since = None
            while time.monotonic() < deadline:
                if state.wait_for_service(timeout_sec=1.):
                    current = call(state, GetState.Request()).current_state
                    history = status['lifecycle_observations']
                    if not history or history[-1]['state'] != current.label:
                        history.append(dict(wall_s=time.time(), state=current.label))
                    if current.id == State.PRIMARY_STATE_ACTIVE:
                        break
                    if current.id == State.PRIMARY_STATE_INACTIVE:
                        if inactive_since is None:
                            inactive_since = time.monotonic()
                        if probe and status['probe_activation_fallback'] is None and time.monotonic()-inactive_since >= 10.:
                            change = node.create_client(ChangeState, '/slam_toolbox/change_state')
                            request = ChangeState.Request()
                            request.transition.id = Transition.TRANSITION_ACTIVATE
                            status['probe_activation_fallback'] = {'requested_wall_s': time.time()}
                            status['probe_activation_fallback']['success'] = call(change, request).success
                    else:
                        inactive_since = None
                rclpy.spin_once(node, timeout_sec=.2)
            else:
                raise RuntimeError('slam_toolbox did not reach active')
            wait_for_map(lambda: map_status['received'], lambda: rclpy.spin_once(node, timeout_sec=.2), deadline)
            names = call(listing, ListParameters.Request(depth=0)).result.names
            if not names:
                raise RuntimeError('active SLAM declared no parameters')
            params, unset = read_all_parameters(names, lambda key: call(getter, GetParameters.Request(names=[key])).values,
                                                parameter_value_to_python)
            result = {'node': '/slam_toolbox', 'state': 'active', 'first_map_sim_s': status['first_map_sim_s'],
                      'declared_count': len(names),
                      'parameters': params, 'declared_uninitialized': unset}
            if expected_file:
                expected = dict(LOOP_DEFAULTS)
                expected.update(yaml.safe_load(expected_file.read_text())['slam_toolbox']['ros__parameters'])
                result['mismatches'], result['all_config_differences'] = effective_settings(params, expected)
            write_json(logs/'slam_actual_params.json', result)
            if result.get('mismatches'):
                raise RuntimeError('active SLAM parameters differ; see slam_actual_params.json')
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.25)
                if probe and status['pose_graph_nodes'] is not None and status['first_scan_sim_s'] is not None:
                    break
                if probe and time.monotonic() > deadline:
                    raise RuntimeError('No graph node count available after activation; see slam_graph.json')
                if (logs/'finish_slam_observer').is_file():
                    break
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            if status['pose_graph_nodes'] is None:
                status['unavailable_reason'] = 'no nonempty ADD SPHERE graph message received'
            write_json(logs/'slam_graph.json', status)
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--logs', type=Path, required=True)
    parser.add_argument('--probe', action='store_true')
    parser.add_argument('--params', type=Path)
    args = parser.parse_args()
    observe(args.logs, args.probe, args.params)
