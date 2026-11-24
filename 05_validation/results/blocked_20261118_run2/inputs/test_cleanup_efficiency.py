import unittest
from dataclasses import replace
from unittest.mock import patch
import numpy as np
from frontier_core import Candidate, reachable_geometry, world_to_grid
from frontier_cleanup import local_first, on_route_cleanup, find_cleanup_viewpoints
from frontier_selector import FrontierSelector, local_evidence


class CleanupEfficiencyTests(unittest.TestCase):
    def room(self):
        a=np.zeros((60,60),dtype=int)
        a[[0,-1],:]=100; a[:,[0,-1]]=100
        return a

    def candidate(self,x,y,d,gain=.0025):
        return Candidate(x,y,0,1,d,gain/(1+d),gain,'cleanup')

    def test_local_small_gain_precedes_remote_but_remote_is_preserved(self):
        near=self.candidate(1,1,1.3);far=self.candidate(10,1,14.2,.025)
        self.assertGreater(far.score,near.score)
        self.assertEqual(local_first([far,near]),[near,far])
        self.assertEqual(local_first([far]),[far])

    def test_route_detour_accepts_onward_point_rejects_side_trip(self):
        a=self.room();destination=Candidate(4.55,2.55,0,10,4,1)
        onward=self.candidate(1.55,2.55,1)
        side=self.candidate(1.55,4.55,3)
        self.assertEqual(on_route_cleanup([side,onward],destination,a,.1,(0,0,0)),[onward])

    def test_disconnected_observation_is_not_a_shortcut(self):
        a=self.room();a[:,30]=100
        destination=Candidate(2.55,2.55,0,10,2,1)
        across=self.candidate(3.55,2.55,1)
        self.assertEqual(on_route_cleanup([across],destination,a,.1,(0,0,0)),[])

    def test_opportunistic_edges_require_observed_wall_proximity(self):
        a=self.room();a[25,20:30]=-1
        general,_=find_cleanup_viewpoints(a,.1,(0,0,0),(.55,2.55))
        wall_only,_=find_cleanup_viewpoints(a,.1,(0,0,0),(.55,2.55),wall_edges_only=True)
        self.assertTrue(general);self.assertEqual(wall_only,[])

    def test_opportunistic_limit_keeps_regular_exploration_available(self):
        a=self.room();selector=FrontierSelector()
        selector.visits=[dict(x=.55,y=2.55,evidence=local_evidence(a,.1,(0,0,0),(.55,2.55)),
                              low_gain=False,succeeded=True)]
        regular=Candidate(4.55,2.55,0,10,4,1)
        cleanup=self.candidate(1.55,2.55,1)
        info=dict(robot_in_safe_free_space=True,clusters=1)
        with patch('frontier_selector.find_frontiers',return_value=([regular],info)), \
             patch('frontier_selector.visible_unknown_area',return_value=1.), \
             patch('frontier_selector.find_cleanup_viewpoints',return_value=([cleanup],{})):
            cs,_=selector.select(a,.1,(0,0,0),(.55,2.55),0)
            self.assertTrue(cs[0].opportunistic)
            self.assertEqual(cs[-1].kind,'frontier')
            selector.cleanup_opportunistic_attempts=selector.settings.cleanup_opportunistic_limit
            cs,_=selector.select(a,.1,(0,0,0),(.55,2.55),0)
            self.assertEqual(cs[0].kind,'frontier')

    def test_last_obstacle_map_now_selects_nearby_before_cross_map_trip(self):
        from pathlib import Path
        import json
        p=Path(__file__).resolve().parents[2]/'05_validation/results/obstacles_validation'
        m=json.loads((p/'pre_cleanup_map.json').read_text())
        a=np.load(p/'pre_cleanup_map.npy');run=json.loads((p/'run.json').read_text())
        start=next(e for e in run['events'] if e['event']=='cleanup_started')
        s=min(run['samples'],key=lambda s:abs(s['elapsed_wall_s']-start['elapsed_wall_s']))
        cs,info=FrontierSelector().select(a,m['resolution'],(*m['origin'],0),(s['x'],s['y']),0)
        self.assertEqual(info['clusters'],0)
        self.assertLess(cs[0].travel_distance,3.)
        self.assertGreater(info['cleanup_cost_filtered'],0)
        self.assertTrue(all(c.travel_distance<=4 or c.protects_open_unknown for c in cs))
        _,margin,dist=reachable_geometry(a,m['resolution'],(*m['origin'],0),(s['x'],s['y']),.23)
        for c in cs:
            col,row=world_to_grid(c.x,c.y,m['resolution'],(*m['origin'],0))
            self.assertGreaterEqual(margin[row,col],.35)
            self.assertGreaterEqual(dist[row,col],0)

    def test_wall_gain_cost_gate_preserves_open_unknown_and_regular_goals(self):
        selector=FrontierSelector();remote=self.candidate(10,1,14,.0225)
        self.assertEqual(selector.cleanup_cost_reason(remote),'low_gain_long_trip')
        self.assertIsNone(selector.cleanup_cost_reason(replace(remote,protects_open_unknown=True)))
        self.assertIsNone(selector.cleanup_cost_reason(replace(remote,kind='frontier')))
        self.assertIsNone(selector.cleanup_cost_reason(self.candidate(1,1,4,.0025)))
        self.assertIsNone(selector.cleanup_cost_reason(self.candidate(1,1,8,.12)))

    def test_actual_distance_budget_includes_early_cleanup(self):
        a=self.room();s=FrontierSelector();c=replace(self.candidate(1,1,1,.2),opportunistic=True)
        before=s.begin(c,a,.1,(0,0,0))
        s.finish(c,before,a,.1,(0,0,0),1,True,travel_m=8.)
        self.assertEqual(s.cleanup_wall_travel_m,8.)
        self.assertEqual(s.cleanup_cost_reason(self.candidate(2,1,3,.2)),'wall_cleanup_budget')
        self.assertIsNone(s.cleanup_cost_reason(replace(c,protects_open_unknown=True),50.))

    def test_nav2_longer_path_is_checked_again(self):
        s=FrontierSelector();c=self.candidate(1,1,1)
        self.assertIsNone(s.cleanup_cost_reason(c))
        self.assertEqual(s.cleanup_cost_reason(c,6.),'low_gain_long_trip')

    def test_observed_open_unknown_is_protected(self):
        a=self.room();a[25,25]=-1
        cs,_=find_cleanup_viewpoints(a,.1,(0,0,0),(.55,2.55))
        self.assertTrue(cs)
        self.assertTrue(all(c.protects_open_unknown for c in cs))

    def test_replayed_long_low_gain_trip_is_filtered(self):
        from pathlib import Path
        import json
        p=Path(__file__).resolve().parents[2]/'05_validation/results/efficient_loop_repeat/run.json'
        run=json.loads(p.read_text())
        c=next(e for e in run['events'] if e['event']=='goal_sent' and
               e['kind']=='cleanup' and e['travel_distance']>10)
        goal=Candidate(**{k:v for k,v in c.items() if k not in ('event','elapsed_wall_s')})
        self.assertEqual(FrontierSelector().cleanup_cost_reason(goal),'low_gain_long_trip')


if __name__=='__main__':unittest.main()
