import unittest
import numpy as np
from evaluate_coverage import enclosed_free

class CoverageTests(unittest.TestCase):
    def test_excludes_outside_and_walls(self):
        wall=np.zeros((12,12),bool)
        wall[2,2:10]=True;wall[9,2:10]=True;wall[2:10,2]=True;wall[2:10,9]=True
        inside=enclosed_free(wall,(5,5))
        self.assertEqual(int(inside.sum()),36)
        self.assertFalse(inside[0,0]);self.assertFalse(inside[2,3])

    def test_open_environment_not_claimed_complete(self):
        with self.assertRaises(ValueError): enclosed_free(np.zeros((10,10),bool),(5,5))

if __name__=='__main__':unittest.main()
