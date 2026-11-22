#!/usr/bin/env python3
"""Observe actual A images/detections and B map conversions; never publish control."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.clock import ClockType
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener, TransformException
from sensor_msgs.msg import Image, CameraInfo
from g13_interfaces.msg import SignDetection, MappedObservation
from g13_localization.core import transform_pose
from rosidl_runtime_py.convert import message_to_ordereddict
from cv_bridge import CvBridge


def ns(stamp):
    return stamp.sec*1000000000+stamp.nanosec


def pose_arrays(pose):
    p,q = pose.position,pose.orientation
    return [p.x,p.y,p.z],[q.x,q.y,q.z,q.w]


class Probe(Node):
    def __init__(self, output, evidence):
        super().__init__('b_live_handoff_probe', parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.output,self.evidence = output,evidence
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer,self)
        self.bridge = CvBridge()
        self.start = time.monotonic()
        self.images,self.infos,self.raw,self.mapped = {},{},{},{}
        self.checked,self.camera_pending,self.camera_rows = {},{},[]
        self.last_capture = 0
        self.counts = {}
        self.subs = [self.create_subscription(Image,'/inspection_camera/image',self.image,qos_profile_sensor_data),
                     self.create_subscription(CameraInfo,'/inspection_camera/camera_info',lambda m:self.infos.update({ns(m.header.stamp):m}),qos_profile_sensor_data),
                     self.create_subscription(SignDetection,'/inspection/detections',self.detection,10),
                     self.create_subscription(MappedObservation,'/inspection/mapped_observations',self.mapping,10)]

    def image(self,m):
        self.counts['image'] = self.counts.get('image',0)+1
        key=ns(m.header.stamp)
        image=self.bridge.imgmsg_to_cv2(m,desired_encoding='bgr8')
        self.images[key]={'frame':m.header.frame_id,'width':m.width,'height':m.height,
                          'sha256_bgr':hashlib.sha256(image.tobytes()).hexdigest()}
        now=self.get_clock().now().nanoseconds
        if time.monotonic()-self.start > 10 and key not in self.camera_pending:
            self.camera_pending[key]={'received_sim':now,'received_wall':time.monotonic()}
        if time.monotonic()-self.last_capture > 3:
            cv2.imwrite(str(self.output/'latest_camera.png'),image)
            (self.output/'latest_camera_info.json').write_text(json.dumps({'stamp_ns':key,'frame':m.header.frame_id}))
            self.last_capture=time.monotonic()

    def detection(self,m):
        self.counts['detections'] = self.counts.get('detections',0)+1
        self.raw[ns(m.header.stamp)]=m
        with (self.output/'detections.jsonl').open('a') as f:
            f.write(json.dumps(message_to_ordereddict(m))+'\n')

    def mapping(self,m):
        self.counts['mapped'] = self.counts.get('mapped',0)+1
        self.mapped[ns(m.header.stamp)]=m
        with (self.output/'mapped.jsonl').open('a') as f:
            f.write(json.dumps(message_to_ordereddict(m))+'\n')

    def update(self):
        now=self.get_clock().now().nanoseconds
        for key,row in list(self.camera_pending.items()):
            info=self.infos.get(key);image=self.images[key]
            try:
                self.buffer.lookup_transform('map',image['frame'],Time(nanoseconds=key,clock_type=ClockType.ROS_TIME))
                tf_ok=True;error=''
            except TransformException as exc:
                tf_ok=False;error=str(exc)
            calibration_ok=(info is not None and info.header.frame_id==image['frame']=='inspection_camera_optical_frame'
                and (info.width,info.height)==(image['width'],image['height'])==(320,240)
                and np.isfinite(info.k).all() and info.k[0]>0 and info.k[4]>0)
            if (tf_ok and calibration_ok) or (now-row['received_sim'])/1e9 >= .4 or time.monotonic()-row['received_wall']>3:
                self.camera_rows.append({'stamp_ns':key,'tf_ok':tf_ok,'calibration_ok':bool(calibration_ok),
                    'image_age_s':(row['received_sim']-key)/1e9,'tf_error':error})
                del self.camera_pending[key]
        for key,mapped in self.mapped.items():
            if key in self.checked or key not in self.raw:
                continue
            raw=self.raw[key]
            # Retry while waiting for original image, calibration and TF discovery.
            image=self.images.get(key); info=self.infos.get(key)
            if image is None or info is None:
                continue
            if not mapped.valid:
                self.checked[key]={'passed':False,'reason':mapped.invalid_reason}
                continue
            try:
                tf=self.buffer.lookup_transform('map',raw.header.frame_id,Time.from_msg(raw.header.stamp,clock_type=ClockType.ROS_TIME))
            except TransformException:
                continue
            t,q=tf.transform.translation,tf.transform.rotation
            rp,rq=pose_arrays(raw.camera_pose)
            expected_p,expected_q=transform_pose([t.x,t.y,t.z],[q.x,q.y,q.z,q.w],rp,rq)
            actual_p,actual_q=pose_arrays(mapped.map_pose)
            # Map->odom may update after B conversion: retain discrepancy and fail
            # rather than silently treating a changed historical TF as identical.
            delta=float(np.linalg.norm(expected_p-np.array(actual_p)))
            qdelta=float(min(np.linalg.norm(expected_q-np.array(actual_q)),np.linalg.norm(expected_q+np.array(actual_q))))
            path=self.evidence/Path(raw.image_ref).name
            saved=cv2.imread(str(path))
            image_ok=saved is not None and hashlib.sha256(saved.tobytes()).hexdigest()==image['sha256_bgr']
            fields_ok=(raw.valid and raw.target_id==mapped.target_id=='sign_exit'
                and raw.class_label==mapped.class_label=='EXIT'
                and raw.header.frame_id==mapped.observation_header.frame_id=='inspection_camera_optical_frame'
                and ns(mapped.observation_header.stamp)==key and mapped.header.frame_id=='map'
                and mapped.image_ref==raw.image_ref and 0 <= raw.reprojection_error_px <= 2
                and info.header.frame_id==raw.header.frame_id and np.isfinite(rp+rq).all()
                and rp[2]>0 and abs(np.linalg.norm(rq)-1)<1e-6)
            self.checked[key]={'passed':bool(fields_ok and image_ok and delta<1e-4 and qdelta<1e-4),
                'pose_discrepancy_m':delta,'quaternion_discrepancy':qdelta,'image_matches_source':image_ok,
                'fields_ok':bool(fields_ok),'stamp_ns':key,'reprojection_error_px':raw.reprojection_error_px}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--evidence-dir',type=Path,required=True);args=parser.parse_args()
    rclpy.init();node=Probe(args.output,args.evidence_dir);error=None
    try:
        end=time.monotonic()+180
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.05);node.update()
            good=sum(r['passed'] for r in node.checked.values())
            if good>=3 and len(node.camera_rows)>=30 and time.monotonic()-node.start>30:
                break
    except Exception as exc:
        error=str(exc)
    good=sum(r['passed'] for r in node.checked.values())
    camera_ok=len(node.camera_rows)>=10 and all(r['tf_ok'] and r['calibration_ok'] and -.02<=r['image_age_s']<=1 for r in node.camera_rows)
    passed=good>=3 and camera_ok and error is None
    report={'status':'passed' if passed else 'failed','counts':node.counts,
        'distinct_validated_detections':good,'observation_checks':node.checked,
        'camera_exact_stamp_checks':node.camera_rows,'error':error,
        'scope':'isolated configured single-board actual image-derived ROS handoff; no C registration or identity discovery'}
    (args.output/'probe.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ['camera_exact_stamp_checks','observation_checks']},indent=2))
    node.destroy_node();rclpy.shutdown()
    return 0 if passed else 1

if __name__=='__main__':
    raise SystemExit(main())
