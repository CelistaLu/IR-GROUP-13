import math
import unittest
import numpy as np
from g13_localization.core import (WheelOdometry, transform_pose, validate_detection,
                                   map_area, sinc_and_derivative)

class OdometryTests(unittest.TestCase):
    def test_absolute_encoder_offsets_do_not_move_robot(self):
        odom=WheelOdometry(); self.assertIsNone(odom.update(1,10,20))
        s=odom.update(1.1,10,20); np.testing.assert_allclose([s.x,s.y,s.yaw],0)
    def test_straight_measured_angle(self):
        o=WheelOdometry(); o.update(1,0,0); s=o.update(1.1,1,1)
        np.testing.assert_allclose([s.x,s.y,s.yaw,s.linear,s.angular],[.033,0,0,.33,0],atol=1e-12)
    def test_reverse(self):
        o=WheelOdometry();o.update(1,0,0); s=o.update(1.1,-1,-1)
        self.assertAlmostEqual(s.x,-.033)
    def test_in_place_left_turn(self):
        o=WheelOdometry();o.update(1,0,0);s=o.update(1.1,-1,1)
        np.testing.assert_allclose([s.x,s.y,s.yaw],[0,0,.066/.287],atol=1e-12)
    def test_exact_arc(self):
        o=WheelOdometry();o.update(1,0,0);s=o.update(1.1,.5,1.5)
        turn=.033/.287; radius=.033/turn
        np.testing.assert_allclose([s.x,s.y],[radius*math.sin(turn),radius*(1-math.cos(turn))],atol=1e-12)
    def test_closed_circle(self):
        o=WheelOdometry(max_gap=1);o.update(1,0,0)
        turn=2*math.pi/200;radius=.5
        l=(radius-.287/2)*turn/.033;r=(radius+.287/2)*turn/.033
        for i in range(1,201): s=o.update(1+i*.1,i*l,i*r)
        np.testing.assert_allclose([s.x,s.y,s.yaw],0,atol=1e-11)
    def test_small_turn_stable(self):
        self.assertEqual(sinc_and_derivative(0),(1,0))
        o=WheelOdometry();o.update(1,0,0);s=o.update(1.1,1,1+1e-12)
        self.assertTrue(np.isfinite(s.covariance).all());self.assertAlmostEqual(s.x,.033)
    def test_covariance_symmetric_positive(self):
        o=WheelOdometry();o.update(1,0,0)
        rng=np.random.default_rng(13);left=right=0
        for i in range(1,100):
            left+=rng.uniform(-1,1);right+=rng.uniform(-1,1)
            s=o.update(1+i*.1,left,right)
            np.testing.assert_allclose(s.covariance,s.covariance.T)
            self.assertGreaterEqual(np.linalg.eigvalsh(s.covariance).min(),-1e-10)
        self.assertGreater(np.trace(s.covariance),3e-6)
    def test_invalid_geometry(self):
        for kw in ({'radius':0},{'separation':-1},{'max_gap':float('nan')},{'distance_noise':-1}):
            with self.subTest(kw=kw),self.assertRaises(ValueError):WheelOdometry(**kw)
    def test_nonfinite_does_not_change_anchor(self):
        o=WheelOdometry();o.update(1,0,0)
        with self.assertRaises(ValueError):o.update(1.1,float('nan'),1)
        s=o.update(1.2,1,1);self.assertAlmostEqual(s.x,.033)
    def test_duplicate_stamp_rejected_without_motion(self):
        o=WheelOdometry();o.update(1,0,0)
        with self.assertRaisesRegex(ValueError,'duplicate'):o.update(1,1,1)
        s=o.update(1.1,1,1);self.assertAlmostEqual(s.x,.033)
    def test_clock_reset_latches_fault(self):
        o=WheelOdometry();o.update(2,0,0)
        with self.assertRaisesRegex(ValueError,'clock_reversed'):o.update(1,1,1)
        with self.assertRaisesRegex(ValueError,'clock_reversed'):o.update(2.1,1,1)
    def test_encoder_gap_latches_fault(self):
        o=WheelOdometry();o.update(1,0,0)
        with self.assertRaisesRegex(ValueError,'encoder_gap'):o.update(2,1,1)
    def test_encoder_reset_jump_latches_fault(self):
        o=WheelOdometry();o.update(1,100,100)
        with self.assertRaisesRegex(ValueError,'encoder_jump'):o.update(1.1,0,0)
    def test_wrapped_encoders(self):
        o=WheelOdometry(wrapped=True,max_gap=.1,max_wheel_speed=20)
        o.update(1,3.1,3.1);s=o.update(1.05,-3.1,-3.1)
        self.assertAlmostEqual(s.x,(2*math.pi-6.2)*.033)
    def test_wrap_sampling_ambiguity_rejected(self):
        with self.assertRaisesRegex(ValueError,'unambiguous'):WheelOdometry(wrapped=True)

class PoseTests(unittest.TestCase):
    def test_optical_forward_is_robot_forward(self):
        # Optical z forward, x right, y down -> body x forward,y left,z up.
        p,q=transform_pose([.064,-.047,.107],[-.5,.5,-.5,.5],[0,0,2],[0,0,0,1])
        np.testing.assert_allclose(p,[2.064,-.047,.107],atol=1e-12)
    def test_map_camera_rotation_and_translation(self):
        p,q=transform_pose([2,3,1],[0,0,math.sqrt(.5),math.sqrt(.5)],[1,0,0],[0,0,0,1])
        np.testing.assert_allclose(p,[2,4,1],atol=1e-12)
    def test_sign_position_not_camera_position(self):
        p,q=transform_pose([1,2,3],[0,0,0,1],[0,0,2],[0,0,0,1])
        self.assertEqual(p.tolist(),[1,2,5])
    def test_bad_quaternion(self):
        with self.assertRaises(ValueError):transform_pose([0,0,0],[0,0,0,0],[0,0,2],[0,0,0,1])
    def test_nonfinite_position(self):
        with self.assertRaises(ValueError):transform_pose([0,0,0],[0,0,0,1],[float('inf'),0,2],[0,0,0,1])
    def test_scaled_quaternion_normalizes(self):
        p,q=transform_pose([0,0,0],[0,0,0,2],[1,2,3],[0,0,0,3])
        np.testing.assert_allclose(q,[0,0,0,1])

class DetectionTests(unittest.TestCase):
    def kwargs(self):
        return dict(stamp=10,now=10.2,frame='camera_optical',target_id='sign_valve',class_label='VALVE',
            position=[0,0,2],orientation=[0,0,0,1],error=1.0,image_ref='frames/1.png',valid=True,
            required={'sign_valve':'VALVE'},optical_frame='camera_optical')
    def test_valid(self):validate_detection(**self.kwargs())
    def test_anonymous_detection_accepts_each_scene_class(self):
        required = {'electric_02':'ELECTRIC', 'electric_03':'ELECTRIC',
                    'valve_02':'VALVE', 'valve_03':'VALVE', 'exit_02':'EXIT'}
        for label in ('ELECTRIC', 'VALVE', 'EXIT'):
            with self.subTest(label=label):
                validate_detection(**(self.kwargs() | dict(target_id='', class_label=label,
                                                           required=required)))
    def test_anonymous_detection_rejects_classes_outside_scene(self):
        for label, required in [('EXIT', {'valve':'VALVE'}),
                                ('UNKNOWN', {'valve':'VALVE'}),
                                ('', {'valve':'VALVE'}), ('VALVE', {})]:
            with self.subTest(label=label, required=required), self.assertRaisesRegex(
                    ValueError, 'unexpected_target_or_class'):
                validate_detection(**(self.kwargs() | dict(target_id='', class_label=label,
                                                           required=required)))
    def test_nonempty_ids_still_require_exact_scene_identity_and_class(self):
        required = {'sign_valve':'VALVE', 'sign_exit':'EXIT'}
        for patch in ({'target_id':'unknown'}, {'target_id':'C_VALVE_1'},
                      {'target_id':' '}, {'target_id':None},
                      {'target_id':'sign_exit', 'class_label':'VALVE'}):
            with self.subTest(patch=patch), self.assertRaisesRegex(
                    ValueError, 'unexpected_target_or_class'):
                validate_detection(**(self.kwargs() | dict(required=required) | patch))
        validate_detection(**(self.kwargs() | dict(required=required)))
    def test_anonymous_detection_keeps_quality_frame_and_time_guards(self):
        cases=[{'stamp':0}, {'stamp':11}, {'stamp':8}, {'frame':'camera_link'},
               {'image_ref':''}, {'valid':False}, {'error':float('nan')},
               {'error':-1}, {'error':10}, {'position':[0,0,-2]},
               {'position':[0,0,20]}, {'position':[float('nan'),0,2]},
               {'orientation':[0,0,0,0]}]
        for patch in cases:
            with self.subTest(patch=patch), self.assertRaises(ValueError):
                validate_detection(**(self.kwargs() | dict(target_id='') | patch))
    def test_rejected_conditions(self):
        cases=[{'stamp':0},{'stamp':11},{'stamp':8},{'frame':'camera_link'},
               {'target_id':'unknown'},{'class_label':'EXIT'},{'image_ref':''},{'valid':False},
               {'error':float('nan')},{'error':-1},{'error':10},{'position':[0,0,-2]},
               {'position':[0,0,20]},{'orientation':[0,0,0,0]}]
        for patch in cases:
            with self.subTest(patch=patch),self.assertRaises(ValueError):validate_detection(**(self.kwargs()|patch))
    def test_area_not_coverage_ratio(self):
        a=map_area(2,2,.5,[-1,0,20,100]);self.assertEqual(a,{'known_area_m2':.75,'known_free_area_m2':.5})
    def test_invalid_grid(self):
        for cells in ([-1,0],[-2,0,0,0],[0,0,0,101]):
            with self.assertRaises(ValueError):map_area(2,2,.05,cells)

if __name__=='__main__':unittest.main()
