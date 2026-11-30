import math
import unittest
import numpy as np
from evaluate_clearance import centre_clearance


class ClearanceTests(unittest.TestCase):
    def test_rectangle_inside_edge_and_outside(self):
        points=np.array([[0.,0.],[1.,0.],[1.5,0.],[2.,2.]])
        np.testing.assert_allclose(centre_clearance(points,[(0,0,2,2,0)]),[-1,0,.5,math.sqrt(2)])

    def test_rotated_rectangle(self):
        points=np.array([[0.,2.5],[1.,0.]])
        np.testing.assert_allclose(centre_clearance(points,[(0,0,4,1,math.pi/2)]),[.5,.5])


if __name__=='__main__': unittest.main()
