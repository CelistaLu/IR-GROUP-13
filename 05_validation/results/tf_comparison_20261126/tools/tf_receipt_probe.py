"""Diagnostic-only passive /tf receiver. ROS /clock supplies simulation receive time.

No TF queries, truth topics, parameters of other nodes, motion or mission input.
Signed age is receipt_sim_time - TF stamp: negative means a future-dated stamp.
"""
import argparse
import json
from pathlib import Path
import signal
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from tf2_msgs.msg import TFMessage

parser = argparse.ArgumentParser()
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
node = Node('tf_comparison_receipt_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
rows = []
done = False
def receive(message):
    now = node.get_clock().now().nanoseconds/1e9
    monotonic = time.monotonic()
    if now <= 0:
        return
    for transform in message.transforms:
        parent, child = transform.header.frame_id.lstrip('/'), transform.child_frame_id.lstrip('/')
        if (parent, child) not in [('map', 'odom'), ('odom', 'base_footprint')]:
            continue
        stamp = transform.header.stamp.sec+transform.header.stamp.nanosec/1e9
        rows.append({'edge': parent+'->'+child, 'received_sim_s': now,
                     'received_monotonic_s': monotonic,
                     'stamp_sim_s': stamp, 'signed_age_ms': (now-stamp)*1000.})
def shutdown(signum, frame):
    global done
    done = True
signal.signal(signal.SIGINT, shutdown)
signal.signal(signal.SIGTERM, shutdown)
sub = node.create_subscription(TFMessage, '/tf', receive,
    QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT))
try:
    while rclpy.ok() and not done:
        rclpy.spin_once(node, timeout_sec=.1)
finally:
    with args.output.open('x') as stream:
        for row in rows:
            stream.write(json.dumps(row)+'\n')
    print('Saved TF receipt samples:', len(rows), flush=True)
    node.destroy_node()
    rclpy.try_shutdown()
