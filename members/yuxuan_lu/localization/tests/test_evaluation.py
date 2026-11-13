import unittest
from g13_localization.evaluation import score_targets

class EvaluationTests(unittest.TestCase):
    def setUp(self):
        self.truth=[dict(id='sign_valve',frame='world',position=[0.1,2.3,.34],**{'class':'VALVE'})]
        self.row=dict(target_id='sign_valve',class_label='VALVE',stamp=2,frame_id='map',x=2.1,y=2.3,z=.34,image_ref='frame.png')
        self.align=dict(x=-2,y=0,z=0,yaw=0)
    def test_alignment_not_identity(self):
        s=score_targets([self.row],self.truth,self.align,.1)
        self.assertTrue(s['all_required_targets_correct'])
        self.assertFalse(score_targets([self.row],self.truth,dict(x=0,y=0,z=0,yaw=0),.1)['all_required_targets_correct'])
    def test_missing_target_fails(self):
        s=score_targets([],self.truth,self.align,.1)
        self.assertFalse(s['all_required_targets_correct']);self.assertEqual(s['missing_ids'],['sign_valve'])
    def test_bad_class_fails(self):
        s=score_targets([self.row|{'class_label':'EXIT'}],self.truth,self.align,.1)
        self.assertEqual(s['correct_unique_targets'],0)
    def test_duplicate_does_not_inflate_count(self):
        with self.assertRaisesRegex(ValueError,'duplicate'):score_targets([self.row,self.row],self.truth,self.align,.1)
    def test_invalid_rows_raise(self):
        for patch in ({'x':float('nan')},{'image_ref':''},{'frame_id':'world'},{'target_id':'wrong'}):
            with self.subTest(patch=patch),self.assertRaises(ValueError):score_targets([self.row|patch],self.truth,self.align,.1)
    def test_positive_tolerance(self):
        with self.assertRaises(ValueError):score_targets([self.row],self.truth,self.align,-1)
