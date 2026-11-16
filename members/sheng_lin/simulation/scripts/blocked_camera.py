#!/usr/bin/env python3
"""Bridge the existing RGB sensor with its actual SDF optical extrinsics."""
import argparse
import json
from pathlib import Path
import signal
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
FRAME = 'inspection_camera_optical_frame'

def camera_translation(path):
    model = ET.parse(path).getroot().find('model')
    base = model.find("link[@name='base_link']")
    camera = model.find("link[@name='camera_link']")
    sensor = camera.find("sensor[@name='inspection_rgb']")
    if sensor is None or sensor.get('type') != 'camera':
        raise ValueError('Expected inspection_rgb camera sensor')
    def pose(element, allowed):
        p = element.find('pose')
        if p is None:
            return [0.0] * 6
        if p.get('relative_to', '') not in allowed:
            raise ValueError('Unsupported relative_to: ' + str(p.attrib))
        values = [float(v) for v in p.text.split()]
        if len(values) != 6 or any(abs(v) > 1e-9 for v in values[3:]):
            raise ValueError('Nonzero rotations require full pose composition')
        return values
    b = pose(base, ('', '__model__'))
    c = pose(camera, ('', '__model__'))
    s = pose(sensor, ('', 'camera_link'))
    return [c[i] + s[i] - b[i] for i in range(3)]

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--sdf', type=Path, default=ROOT / 'config/tb3_rgb.sdf.xacro')
    args = parser.parse_args()
    xyz = camera_translation(args.sdf)
    print(json.dumps({'parent': 'base_link', 'child': FRAME, 'xyz_m': xyz,
                      'quaternion_xyzw': [-0.5, 0.5, -0.5, 0.5]}), flush=True)
    if args.check:
        return
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import StaticTransformBroadcaster
    rclpy.init()
    node = Node('blocked_camera_extrinsics', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    bridge = None
    try:
        import time
        until = time.monotonic() + 2.0
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
        topics = ['/inspection_camera/image', '/inspection_camera/camera_info']
        if any(node.count_publishers(t) for t in topics):
            raise RuntimeError('Camera publisher already exists; stop the old camera bridge first')
        tf = TransformStamped()
        tf.header.stamp = node.get_clock().now().to_msg()
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = FRAME
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz
        q = tf.transform.rotation
        q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
        broadcaster = StaticTransformBroadcaster(node)
        broadcaster.sendTransform(tf)
        bridge = subprocess.Popen([
            'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
            '/inspection_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/inspection_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '--ros-args', '-r', '__node:=blocked_camera_bridge',
            '-p', 'use_sim_time:=true', '-p', 'override_frame_id:=' + FRAME
        ], start_new_session=True)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if bridge.poll() is not None:
                raise RuntimeError('Camera bridge exited: ' + str(bridge.returncode))
    except KeyboardInterrupt:
        pass
    finally:
        if bridge is not None and bridge.poll() is None:
            import os
            os.killpg(bridge.pid, signal.SIGINT)
            try:
                bridge.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(bridge.pid, signal.SIGTERM)
                bridge.wait(timeout=5)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
