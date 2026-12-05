import json
from pathlib import Path
import unittest
import numpy as np
from frontier_cleanup import clear_view, find_cleanup_viewpoints
from frontier_core import find_frontiers, reachable_geometry, world_to_grid
from frontier_selector import FrontierSelector


class CleanupTests(unittest.TestCase):
    def grid(self):
        a=np.zeros((35,35),dtype=int)
        a[[0,-1],:]=100; a[:,[0,-1]]=100
        a[1,5:25]=-1
        return a

    def test_observe_wall_sliver_from_safe_standoff(self):
        a=self.grid(); robot=(1.5,1.5)
        normal,info=find_frontiers(a,.1,(0,0,0),robot)
        self.assertEqual(normal,[])
        candidates,_=find_cleanup_viewpoints(a,.1,(0,0,0),robot)
        self.assertTrue(candidates)
        _,margin,distance=reachable_geometry(a,.1,(0,0,0),robot,.23)
        for c in candidates:
            col,row=world_to_grid(c.x,c.y,.1,(0,0,0))
            self.assertEqual(a[row,col],0)
            self.assertGreaterEqual(margin[row,col],.35)
            self.assertGreaterEqual(distance[row,col],0)

    def test_no_sight_through_diagonal_wall_corner(self):
        a=np.zeros((5,5),dtype=int); a[1,2]=a[2,1]=100; a[2,2]=-1
        self.assertFalse(clear_view(a,(1,1),(2,2)))

    def test_wall_blocks_isolated_unknown_target(self):
        a=np.full((30,30),100); a[3:20,3:12]=0
        a[8,20]=-1; a[8,19]=0
        candidates,_=find_cleanup_viewpoints(a,.1,(0,0,0),(.7,.7))
        self.assertEqual(candidates,[])

    def test_fully_known_room_does_not_chase_outside_map(self):
        a=self.grid(); a[a<0]=0
        candidates,_=find_cleanup_viewpoints(a,.1,(0,0,0),(1.5,1.5))
        self.assertEqual(candidates,[])

    def test_cleanup_attempts_bounded(self):
        a=self.grid(); selector=FrontierSelector()
        candidates,_=selector.select(a,.1,(0,0,0),(1.5,1.5),0)
        self.assertTrue(candidates); c=candidates[0]
        for i in range(selector.settings.cleanup_max_attempts): selector.defer(c,i)
        candidates,info=selector.select(a,.1,(0,0,0),(1.5,1.5),100)
        self.assertEqual(candidates,[])
        self.assertEqual(info['cleanup_stop_reason'],'cleanup_attempt_limit')

    def test_no_progress_stops_cleanup(self):
        a=self.grid(); selector=FrontierSelector()
        candidates,_=selector.select(a,.1,(0,0,0),(1.5,1.5),0); c=candidates[0]
        before=selector.begin(c,a,.1,(0,0,0))
        for i in range(2): selector.finish(c,before,a,.1,(0,0,0),i,True)
        candidates,info=selector.select(a,.1,(0,0,0),(1.5,1.5),100)
        self.assertEqual(candidates,[])
        self.assertEqual(info['cleanup_stop_reason'],'cleanup_no_progress_limit')

    def test_live_residual_map_has_safe_observation_points(self):
        folder=Path(__file__).resolve().parents[2]/'05_validation/results/optimized_live_20261114_01'
        a=np.load(folder/'final_map.npy'); m=json.loads((folder/'final_map.json').read_text())
        last=json.loads((folder/'run.json').read_text())['samples'][-1]
        cs,info=FrontierSelector().select(a,m['resolution'],(*m['origin'],0),(last['x'],last['y']),0)
        self.assertEqual(info['clusters'],0)
        # Geometry remains safe; the agreed cost policy now skips distant slivers.
        geometry,_=find_cleanup_viewpoints(a,m['resolution'],(*m['origin'],0),(last['x'],last['y']))
        self.assertTrue(geometry)
        self.assertTrue(all(c.kind=='cleanup' for c in geometry))
        self.assertEqual(cs,[])
        self.assertEqual(info['cleanup_stop_reason'],'cleanup_cost_limit')


if __name__=='__main__': unittest.main()
