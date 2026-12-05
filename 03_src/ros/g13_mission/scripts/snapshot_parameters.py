"""Read-only test-harness probe; avoids SLAM's uninitialized stack_size parameter."""
import argparse
import json
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rcl_interfaces.srv import GetParameters

parser = argparse.ArgumentParser()
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--only-selected', action='store_true')
args = parser.parse_args()
rclpy.init()
node = Node('mission_test_parameter_snapshot')
result = {}
for name, parameters in {
    'slam_toolbox': ['use_sim_time', 'mode', 'base_frame', 'resolution', 'transform_timeout',
                     'restamp_tf', 'map_update_interval', 'transform_publish_period', 'tf_buffer_duration'],
    'behavior_server': ['use_sim_time', 'behavior_plugins', 'spin.plugin', 'max_rotational_vel',
                        'min_rotational_vel', 'rotational_acc_lim']
}.items():
    client = node.create_client(GetParameters, f'/{name}/get_parameters')
    values = result[name] = {}
    if not client.wait_for_service(timeout_sec=15.):
        values['error'] = 'parameter_service_unavailable'
        continue
    for parameter in parameters:
        future = client.call_async(GetParameters.Request(names=[parameter]))
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.)
        if not future.done() or future.exception():
            values[parameter] = {'error': 'request_failed_or_timed_out'}
        elif not future.result().values:
            values[parameter] = {'error': 'not_initialized'}
        else:
            values[parameter] = parameter_value_to_python(future.result().values[0])
args.output.write_text(json.dumps(result, indent=2))
print(json.dumps(result, indent=2), flush=True)
node.destroy_node()
rclpy.shutdown()
if not args.only_selected:
    from slam_observer import observe
    observe(args.output.parent, probe=False, save_prefix=False)
