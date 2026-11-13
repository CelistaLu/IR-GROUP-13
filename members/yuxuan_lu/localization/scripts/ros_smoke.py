#!/usr/bin/env python3
"""ROS-only smoke tests, no Gazebo. Run in an isolated ROS_DOMAIN_ID after build.

These tests publish SYNTHETIC JointState/detections; they are not project results.
"""
import math,time,unittest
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

if __name__=='__main__':unittest.main()
