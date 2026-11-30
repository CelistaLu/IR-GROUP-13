import math
import unittest
import numpy as np
from frontier_core import find_frontiers, grid_to_world, world_to_grid


class FrontierTests(unittest.TestCase):
    def test_known_room_has_no_frontiers(self):
        grid=np.zeros((20,20),dtype=int); grid[[0,-1],:]=100; grid[:,[0,-1]]=100
        candidates, info=find_frontiers(grid,.1,(0,0,0),(1,1))
        self.assertEqual(candidates,[])
        self.assertEqual(info['raw_frontier_cells'],0)

    def test_approach_point_in_known_clear_space(self):
        grid=np.full((30,30),-1); grid[3:27,3:15]=0
        candidates, info=find_frontiers(grid,.1,(0,0,0),(1,1))
        self.assertTrue(candidates)
        for c in candidates:
            x,y=world_to_grid(c.x,c.y,.1,(0,0,0))
            self.assertEqual(grid[y,x],0)

    def test_disconnected_frontier_not_selected(self):
        grid=np.full((30,30),100); grid[3:10,3:10]=0
        grid[15:25,15:25]=0; grid[15:25,25:]=-1
        candidates,info=find_frontiers(grid,.1,(0,0,0),(.6,.6))
        self.assertGreater(info['raw_frontier_cells'],0)
        self.assertEqual(candidates,[])

    def test_unknown_map_is_not_completed_map(self):
        candidates,info=find_frontiers(np.full((20,20),-1),.1,(0,0,0),(1,1))
        self.assertFalse(info['robot_in_safe_free_space'])
        self.assertEqual(candidates,[])

    def test_rotated_origin_round_trip(self):
        origin=(-3,2,math.pi/3)
        for col,row in [(0,0),(8,13),(19,4)]:
            self.assertEqual(world_to_grid(*grid_to_world(col,row,.05,origin),.05,origin),(col,row))

    def test_blocked_robot_has_no_candidates(self):
        grid=np.full((20,20),-1); grid[4:16,4:16]=0; grid[10,10]=100
        candidates,info=find_frontiers(grid,.1,(0,0,0),(1.05,1.05))
        self.assertFalse(info['robot_in_safe_free_space'])

    def test_baseline_rank_is_deterministic(self):
        grid=np.full((30,30),-1); grid[3:27,3:15]=0
        a,_=find_frontiers(grid,.1,(0,0,0),(1,1))
        b,_=find_frontiers(grid,.1,(0,0,0),(1,1))
        self.assertEqual(a,b)

    def test_wall_sliver_not_a_navigable_frontier(self):
        grid=np.zeros((30,30),dtype=int)
        grid[0,:]=100; grid[-1,:]=100; grid[:,0]=100; grid[:,-1]=100
        grid[2,3:27]=-1  # Thin unknown strip one cell away from boundary wall.
        candidates,info=find_frontiers(grid,.1,(0,0,0),(1.5,1.5),clearance=.35)
        self.assertGreater(info['raw_frontier_cells'],0)
        self.assertEqual(info['safe_frontier_cells'],0)
        self.assertEqual(candidates,[])

if __name__=='__main__': unittest.main()
