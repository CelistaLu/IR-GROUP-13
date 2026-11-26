#!/usr/bin/env python3
"""Synthetic ROS API smoke test only; never counted as simulator/vision evidence."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


def main():
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan, Image
    from tf2_msgs.msg import TFMessage
    from builtin_interfaces.msg import Time

    env = dict(os.environ, ROS_DOMAIN_ID='190', ROS_LOCALHOST_ONLY='1')
    os.environ.update(ROS_DOMAIN_ID='190', ROS_LOCALHOST_ONLY='1')
    rclpy.init()
    node = Node('b_probe_synthetic_api_test')
    pubs = {kind: node.create_publisher(typ, topic, 10) for kind, typ, topic in [
        ('clock', Clock, '/clock'), ('tf', TFMessage, '/tf'),
        ('scan', LaserScan, '/scan'), ('pose', PoseWithCovarianceStamped, '/pose'),
        ('image', Image, '/inspection_camera/image')]}
    with tempfile.TemporaryDirectory(prefix='b_tf_api_smoke_') as tmp:
        path = Path(tmp)/'probe'
        process = subprocess.Popen([sys.executable, str(Path(__file__).with_name('tf_stall_probe.py')),
            '--output', str(path)], env=env)
        try:
            start = time.monotonic()
            while time.monotonic()-start < 6.:
                if process.poll() is not None:
                    raise RuntimeError('Probe exited before API smoke test finished')
                ns = int((time.monotonic()-start+1.)*1e9)
                stamp = Time(sec=ns//10**9, nanosec=ns%10**9)
                pubs['clock'].publish(Clock(clock=stamp))
                transforms = []
                for parent, child in [('map', 'odom'), ('odom', 'base_footprint')]:
                    tf = TransformStamped()
                    tf.header.frame_id, tf.child_frame_id = parent, child
                    tf.header.stamp = stamp
                    tf.transform.rotation.w = 1.
                    transforms.append(tf)
                pubs['tf'].publish(TFMessage(transforms=transforms))
                scan, pose, image = LaserScan(), PoseWithCovarianceStamped(), Image()
                for msg in (scan, pose, image):
                    msg.header.stamp = stamp
                    msg.header.frame_id = 'base_footprint'
                scan.ranges = [1., 1.]
                image.height, image.width, image.step, image.encoding = 1, 1, 3, 'rgb8'
                image.data = [0, 0, 0]
                pubs['scan'].publish(scan)
                pubs['pose'].publish(pose)
                pubs['image'].publish(image)
                rclpy.spin_once(node, timeout_sec=.02)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=15)
            node.destroy_node()
            rclpy.try_shutdown()
        assert process.returncode == 0, process.returncode
        rows = [json.loads(line) for line in (path/'events.jsonl').read_text().splitlines()]
        kinds = {r['kind'] for r in rows}
        assert {'tf', 'scan', 'clock', 'publishers', 'image_tf', 'stop'} <= kinds, kinds
        assert {'map->odom', 'odom->base_footprint'} <= {r['edge'] for r in rows if r['kind'] == 'tf'}
        assert any(r['kind'] == 'tf_metadata_capability' for r in rows)
        print('Synthetic ROS API smoke passed; not simulation or vision validation', flush=True)


if __name__ == '__main__':
    main()
