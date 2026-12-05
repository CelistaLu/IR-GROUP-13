#!/usr/bin/env python3
"""ROS-only smoke tests, no Gazebo. Run in an isolated ROS_DOMAIN_ID after build.

These tests publish SYNTHETIC JointState/detections; they are not project results.
"""
import math,time,unittest
import csv,json,tempfile
from pathlib import Path
from rclpy.parameter import Parameter
from visualization_msgs.msg import MarkerArray
from g13_localization.trace_recorder import TraceRecorder
from g13_localization.observation_markers import ObservationMarkers
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from g13_interfaces.msg import SignDetection,MappedObservation
from g13_localization.wheel_odometry import WheelOdometryNode
from g13_localization.target_mapper import TargetMapper

class RosSmoke(unittest.TestCase):
    def setUp(self):
        rclpy.init();self.io=Node('g13_test_io');self.executor=SingleThreadedExecutor();self.executor.add_node(self.io)
        self.nodes=[self.io]
    def tearDown(self):
        for node in self.nodes:self.executor.remove_node(node);node.destroy_node()
        self.executor.shutdown();rclpy.shutdown()
    def pump(self,seconds=.2):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:self.executor.spin_once(timeout_sec=.01)
    def test_measured_wheel_ros_output(self):
        node=WheelOdometryNode();self.nodes.append(node);self.executor.add_node(node)
        got=[];self.io.create_subscription(Odometry,'/odom',got.append,10)
        pub=self.io.create_publisher(JointState,'/joint_states',10);self.pump(.5)
        for i in range(4):
            msg=JointState();msg.header.stamp=self.io.get_clock().now().to_msg()
            msg.name=['wheel_right_joint','wheel_left_joint'];msg.position=[i*.1,i*.1]
            pub.publish(msg);self.pump(.1)
        self.assertTrue(got,'No ROS odometry received')
        self.assertAlmostEqual(got[-1].pose.pose.position.x,.0099,places=6)
        self.assertEqual(got[-1].child_frame_id,'base_footprint')
    def test_timestamped_map_transform_and_missing_tf(self):
        node=TargetMapper();self.nodes.append(node);self.executor.add_node(node)
        got=[];self.io.create_subscription(MappedObservation,'/inspection/mapped_observations',got.append,10)
        pub=self.io.create_publisher(SignDetection,'/inspection/detections',10);self.pump(.4)
        stamp=(self.io.get_clock().now()-Duration(seconds=.05)).to_msg()
        tf=TransformStamped();tf.header.stamp=stamp;tf.header.frame_id='map'
        tf.child_frame_id='inspection_camera_optical_frame';tf.transform.translation.x=1.0
        tf.transform.rotation.w=1.0;node.buffer.set_transform(tf,'test_only')
        msg=SignDetection();msg.header.stamp=stamp;msg.header.frame_id=tf.child_frame_id
        msg.target_id='sign_valve';msg.class_label='VALVE';msg.camera_pose.position.z=2.0
        msg.camera_pose.orientation.w=1.0;msg.valid=True;msg.image_ref='synthetic/test.png';msg.reprojection_error_px=.1
        pub.publish(msg);self.pump(.2)
        self.assertTrue(got and got[-1].valid)
        self.assertEqual(got[-1].map_pose.position.x,1.0);self.assertEqual(got[-1].map_pose.position.z,2.0)
        self.assertEqual(got[-1].header.stamp,stamp)
        # A later image has no matching dynamic TF: must not silently use latest.
        msg.header.stamp=self.io.get_clock().now().to_msg();pub.publish(msg);self.pump(.6)
        self.assertFalse(got[-1].valid)
        self.assertEqual(got[-1].invalid_reason,'tf_unavailable_at_image_stamp')

    def test_recorder_retries_original_stamp_and_closes_metadata(self):
        with tempfile.TemporaryDirectory() as root:
            node = TraceRecorder(parameter_overrides=[Parameter('output_root', value=root),
                Parameter('run_id', value='synthetic'), Parameter('pose_tf_wait', value=0.4)])
            try:
                msg = Odometry(); msg.header.stamp = self.io.get_clock().now().to_msg()
                msg.pose.pose.orientation.w = 1.0
                node.pose(msg)
                self.assertEqual(len(node.pending.items), 1)
                tf = TransformStamped(); tf.header.stamp = msg.header.stamp
                tf.header.frame_id = 'map'; tf.child_frame_id = 'base_footprint'
                tf.transform.translation.x = 2.0; tf.transform.rotation.w = 1.0
                node.buffer.set_transform(tf, 'synthetic_test_only')
                node.flush_pending()
                self.assertEqual(len(node.pending.items), 0)
            finally:
                node.destroy_node()
            folder = Path(root) / 'synthetic'
            with (folder / 'poses.csv').open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]['map_valid'], 'True')
            self.assertEqual(float(rows[0]['map_x']), 2.0)
            meta = json.loads((folder / 'metadata.json').read_text())
            self.assertEqual(meta['status'], 'closed')
            self.assertEqual(meta['counts']['pose_map_valid'], 1)

    def test_observation_preview_rejects_invalid_and_unknown_targets(self):
        node = ObservationMarkers()
        self.nodes.append(node); self.executor.add_node(node)
        got = []
        self.io.create_subscription(MarkerArray, '/inspection/observation_markers', got.append, 10)
        self.pump(.5)
        msg = MappedObservation(); msg.header.frame_id = 'map'
        msg.header.stamp = self.io.get_clock().now().to_msg()
        msg.target_id = 'sign_valve'; msg.class_label = 'VALVE'
        msg.valid = False; node.receive(msg); self.pump(.1)
        self.assertFalse(got)
        msg.valid = True; msg.target_id = 'unknown'; node.receive(msg); self.pump(.1)
        self.assertFalse(got)
        msg.target_id = 'sign_valve'; msg.map_pose.position.x = 2.0
        node.receive(msg); self.pump(.2)
        self.assertTrue(got)
        self.assertEqual(len(got[-1].markers), 2)
        self.assertIn('unconfirmed', got[-1].markers[1].text)
        self.assertEqual(got[-1].markers[0].pose.position.x, 2.0)
        count = len(got)
        node.receive(msg); self.pump(.1)
        self.assertEqual(len(got), count, 'Duplicate stamps must not refresh evidence')

if __name__=='__main__':unittest.main()
