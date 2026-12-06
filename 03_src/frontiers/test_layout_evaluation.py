"""Check evaluation geometry independently of the online exploration policy."""
import unittest
from pathlib import Path
import numpy as np
from evaluate_layout import scene_rectangles, raster_reference
from evaluate_clearance import centre_clearance

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / '06_experiments/mission_integration_20261124/members/sheng_lin/simulation/config'


class LayoutEvaluationTests(unittest.TestCase):
    def test_supplied_scenes_include_equipment_and_added_obstacles(self):
        base, names = scene_rectangles(CONFIG / 'underground_loop.sdf.xacro')
        added, added_names = scene_rectangles(CONFIG / 'underground_loop_obstacles.sdf.xacro')
        self.assertEqual(len(base), 23)
        self.assertEqual(len(added), 40)
        self.assertTrue(set(names).issubset(added_names))
        self.assertIn('equipment_east', names)

    def test_enclosed_island_is_not_explorable_floor(self):
        # 6x6 outer room with a closed 2x2 island: 36-4 = 32 m2 floor.
        outer = [(0,-3.1,6.4,.2,0),(0,3.1,6.4,.2,0),
                 (-3.1,0,.2,6.4,0),(3.1,0,.2,6.4,0)]
        island = [(0,-.9,2,.2,0),(0,.9,2,.2,0),
                  (-.9,0,.2,2,0),(.9,0,.2,2,0)]
        x,y,wall,inside,safe,_ = raster_reference(outer+island,(-2,0))
        self.assertFalse(inside[np.unravel_index(np.argmin(x*x+y*y),x.shape)])
        self.assertAlmostEqual(inside.sum()*.05**2,32.,delta=.35)
        self.assertTrue(np.all(~safe | inside))
        self.assertFalse(np.any(inside & wall))

    def test_actual_loop_excludes_centre_and_equipment(self):
        rects,_ = scene_rectangles(CONFIG / 'underground_loop.sdf.xacro')
        x,y,wall,inside,safe,_ = raster_reference(rects,(-4.5,0))
        at = lambda px,py: np.unravel_index(np.argmin((x-px)**2+(y-py)**2),x.shape)
        self.assertFalse(inside[at(0,0)])
        self.assertTrue(safe[at(-4.5,0)])
        self.assertTrue(wall[at(4.6,-1)])
        self.assertFalse(inside[at(4.6,-1)])

    def test_horizontal_pipe_projection_has_correct_size(self):
        rects,names = scene_rectangles(CONFIG / 'underground_loop_obstacles.sdf.xacro')
        pipes=[r for r,n in zip(rects,names) if 'pipe' in n]
        self.assertEqual(len(pipes),2)
        for x,y,sx,sy,yaw in pipes:
            self.assertAlmostEqual(sx,1.1)
            self.assertAlmostEqual(sy,.4)
            # 30 cm from the end and 30 cm from the side must agree.
            distances=centre_clearance(np.array([[x+.85,y],[x,y+.5]]),[(x,y,sx,sy,yaw)])
            np.testing.assert_allclose(distances,[.3,.3],atol=1e-8)


if __name__ == '__main__': unittest.main()
