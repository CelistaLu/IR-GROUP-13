"""Query explicit services, avoiding ROS CLI graph cache for readiness checks."""
import json
import sys
import rclpy
from rcl_interfaces.srv import GetParameters
rclpy.init(); node=rclpy.create_node('tf_configuration_audit')
report={}
for name,keys in [('slam_toolbox',['restamp_tf','transform_timeout','transform_publish_period','use_sim_time']),
                  ('controller_server',['FollowPath.transform_tolerance','use_sim_time'])]:
    client=node.create_client(GetParameters,f'/{name}/get_parameters')
    if not client.wait_for_service(timeout_sec=15): raise RuntimeError(f'{name} unavailable')
    request=GetParameters.Request(); request.names=keys
    future=client.call_async(request); rclpy.spin_until_future_complete(node,future,timeout_sec=10)
    if not future.done(): raise RuntimeError('Parameter query timed out')
    report[name]={key: value.bool_value if value.type==1 else value.double_value for key,value in zip(keys,future.result().values)}
print(json.dumps(report,indent=2))
if len(sys.argv)>1:
    from pathlib import Path
    Path(sys.argv[1]).write_text(json.dumps(report,indent=2))
assert report['slam_toolbox']['restamp_tf'] is True
assert report['slam_toolbox']['use_sim_time'] is True
assert report['controller_server']['use_sim_time'] is True
node.destroy_node(); rclpy.shutdown()
