import json
from pathlib import Path
import unittest
import numpy as np
from frontier_core import Candidate, find_frontiers
from frontier_selector import FrontierSelector, local_evidence, visible_unknown_area


class SharedSelectorTests(unittest.TestCase):
    def setUp(self):
        self.grid=np.full((60,60),-1)
        self.grid[5:55,5:35]=0
        self.origin=(0,0,0)
        self.robot=(2.,3.)

    def test_near_point_does_not_hide_far_part_of_cluster(self):
        cs,info=find_frontiers(self.grid,.1,self.origin,self.robot)
        self.assertGreater(len(cs),1)
        self.assertTrue(all(np.hypot(c.x-2,c.y-3)>=.65 for c in cs))

    def test_known_walls_block_information_rays(self):
        grid=np.full((50,50),-1); grid[15:35,15:35]=0
        open_gain=visible_unknown_area(grid,.1,self.origin,(2.5,2.5),1.5)
        grid[15,15:35]=100; grid[34,15:35]=100
        grid[15:35,15]=100; grid[15:35,34]=100
        self.assertGreater(open_gain,0)
        self.assertEqual(visible_unknown_area(grid,.1,self.origin,(2.5,2.5),1.5),0)

    def test_evidence_invariant_to_resizing_and_origin_shift(self):
        padded=np.pad(self.grid,10,constant_values=-1)
        a=local_evidence(self.grid,.1,self.origin,(3.,3.))
        b=local_evidence(padded,.1,(-1,-1,0),(3.,3.))
        np.testing.assert_array_equal(a,b)

    def test_history_survives_cooldown_but_releases_on_new_evidence(self):
        selector=FrontierSelector()
        cs,_=selector.select(self.grid,.1,self.origin,self.robot,0)
        self.assertTrue(cs); c=cs[0]
        before=selector.begin(c,self.grid,.1,self.origin)
        for now in (0,31):
            gain=selector.finish(c,before,self.grid,.1,self.origin,now,True)
            self.assertEqual(gain,0)
        later,info=selector.select(self.grid,.1,self.origin,self.robot,1000)
        self.assertGreater(info['history_filtered'],0)
        self.assertTrue(all(np.hypot(p.x-c.x,p.y-c.y)>=.65 for p in later))
        changed=self.grid.copy(); changed[changed<0]=0
        selector.select(changed,.1,self.origin,self.robot,1001)
        self.assertEqual(selector.visits,[])

    def test_temporary_planner_failure_can_retry(self):
        selector=FrontierSelector(); cs,_=selector.select(self.grid,.1,self.origin,self.robot,0)
        c=cs[0]; selector.defer(c,0)
        blocked,_=selector.select(self.grid,.1,self.origin,self.robot,1)
        self.assertNotIn(c,blocked)
        retried,_=selector.select(self.grid,.1,self.origin,self.robot,31)
        self.assertIn(c,retried)

    def test_missing_map_update_is_not_zero_information(self):
        selector=FrontierSelector(); cs,_=selector.select(self.grid,.1,self.origin,self.robot,0)
        c=cs[0]; before=selector.begin(c,self.grid,.1,self.origin)
        for now in (0,31):
            gain=selector.finish(c,before,self.grid,.1,self.origin,now,True,observation_valid=False)
            self.assertIsNone(gain)
        _,info=selector.select(self.grid,.1,self.origin,self.robot,100)
        self.assertEqual(info['history_filtered'],0)

    def test_replay_observed_start_stall_has_distant_candidate(self):
        folder=Path(__file__).resolve().parents[2]/'05_validation/results/live_demo_20261114_01'
        grid=np.load(folder/'final_map.npy')
        meta=json.loads((folder/'final_map.json').read_text())
        run=json.loads((folder/'run.json').read_text()); last=run['samples'][-1]
        self.assertEqual(run['reason'],'remaining_frontiers_unreachable_or_no_progress')
        cs,info=FrontierSelector().select(grid,meta['resolution'],(*meta['origin'],0),
                                         (last['x'],last['y']),0)
        self.assertTrue(cs)
        self.assertGreaterEqual(np.hypot(cs[0].x-last['x'],cs[0].y-last['y']),.65)


if __name__=='__main__': unittest.main()
