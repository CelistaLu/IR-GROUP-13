#!/usr/bin/env python3
"""Capture a bounded RGB/CameraInfo/TF readiness check (not a detector)."""
import argparse
import json
import math
from pathlib import Path
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True, help='Output prefix for JSON and PNG')
    a = p.parse_args()
    rclpy.init()
    n = Node('blocked_camera_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
    b = Buffer(); listener = TransformListener(b, n)
    images = []; infos = {}; odom = []
    def stamp(h):
        return h.stamp.sec * 1000000000 + h.stamp.nanosec
    def image(m):
        images.append(m)
    def info(m):
        infos[stamp(m.header)] = m
    def speed(m):
        t = m.twist.twist
        odom.append((stamp(m.header), math.hypot(t.linear.x, t.linear.y), abs(t.angular.z)))
    subscriptions = [
        n.create_subscription(Image, '/inspection_camera/image', image, qos_profile_sensor_data),
        n.create_subscription(CameraInfo, '/inspection_camera/camera_info', info, qos_profile_sensor_data),
        n.create_subscription(Odometry, '/odom', speed, qos_profile_sensor_data)]
    started = time.monotonic()
    while time.monotonic() - started < 10:
        rclpy.spin_once(n, timeout_sec=0.1)
    out = {'wall_seconds': time.monotonic() - started, 'image_count': len(images),
           'camera_info_count': len(infos), 'detector_test': False}
    try:
        assert len(images) >= 5, 'Fewer than five image messages in ten wall seconds'
        stamps = [stamp(m.header) for m in images]
        assert all(y > x for x, y in zip(stamps, stamps[1:])), 'Image stamps do not advance'
        out['rate_wall_hz'] = (len(stamps)-1)/out['wall_seconds']
        out['rate_sim_hz'] = (len(stamps)-1)*1e9/(stamps[-1]-stamps[0])
        candidates = [m for m in images[:-1] if stamp(m.header) in infos]
        assert candidates, 'No exact acquisition-time Image/CameraInfo pair'
        m = candidates[-1]; c = infos[stamp(m.header)]
        assert m.header.frame_id == c.header.frame_id == 'inspection_camera_optical_frame', 'Wrong optical frame'
        assert (m.width, m.height) == (c.width, c.height) == (320, 240), 'Unexpected image dimensions'
        assert m.encoding == 'rgb8' and m.step == m.width*3, 'Unexpected image encoding or stride'
        assert c.k[0] > 0 and c.k[4] > 0, 'Missing camera intrinsics'
        age = (n.get_clock().now().nanoseconds-stamp(m.header))/1e9
        assert 0 <= age <= 1.0, 'Image acquisition stamp is stale or in the future'
        tf = b.lookup_transform('map', m.header.frame_id, Time.from_msg(m.header.stamp)).transform
        extr = b.lookup_transform('base_link', m.header.frame_id, Time()).transform
        def transform(t):
            return {'xyz_m': [t.translation.x,t.translation.y,t.translation.z],
                    'quaternion_xyzw': [t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w]}
        recent = [v for v in odom if v[0] >= stamp(m.header)-1000000000 and v[0] <= stamp(m.header)]
        assert len(recent) >= 3, 'Missing fresh odometry at acquisition'
        span = (max(v[0] for v in recent)-min(v[0] for v in recent))/1e9
        assert span >= 0.9, 'Odometry does not cover the stop window'
        vmax = max(v[1] for v in recent); wmax = max(v[2] for v in recent)
        assert vmax <= 0.01 and wmax <= 0.02, 'Robot not stopped for acquisition'
        pubs = {t:n.count_publishers(t) for t in ['/inspection_camera/image','/inspection_camera/camera_info']}
        assert all(v == 1 for v in pubs.values()), 'Expected one publisher per camera topic'
        out.update({'pass':True,'stamp_ns':stamp(m.header),'frame':m.header.frame_id,
                    'image_age_sim_s':age,'width':m.width,'height':m.height,'encoding':m.encoding,
                    'K':list(c.k),'D':list(c.d),'map_T_optical':transform(tf),
                    'base_T_optical':transform(extr),'publisher_counts':pubs,
                    'stop_window_sim_s':1.0,'stop_stamp_span_s':span,'stop_samples':len(recent),
                    'stop_max_v_mps':vmax,'stop_max_w_radps':wmax})
        rgb = np.frombuffer(m.data,dtype=np.uint8).reshape(m.height,m.width,3)
        a.out.parent.mkdir(parents=True,exist_ok=True)
        assert cv2.imwrite(str(a.out.with_suffix('.png')),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR))
    except Exception as e:
        out.update({'pass':False,'error':str(e)})
    finally:
        a.out.parent.mkdir(parents=True,exist_ok=True)
        a.out.with_suffix('.json').write_text(json.dumps(out,indent=2)+'\n')
        print(json.dumps(out),flush=True)
        n.destroy_node(); rclpy.shutdown()
    raise SystemExit(0 if out.get('pass') else 1)

if __name__ == '__main__':
    main()
