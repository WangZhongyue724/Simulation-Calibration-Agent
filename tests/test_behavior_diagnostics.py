"""Guard the sample eligibility and alignment of supplemental behavior metrics."""
import unittest

import numpy as np
import pandas as pd

from src.calibration.evaluation.behavior_diagnostics import lane_positions, paired_profiles, startup_event


class BehaviorDiagnosticTests(unittest.TestCase):
    def test_queue_start_requires_contiguous_stop_and_sustained_motion(self):
        ticks = np.arange(19)
        speed = np.r_[np.zeros(11), 2., 0., [2.]*6]
        track = pd.DataFrame(dict(t=ticks*.1, tick=ticks, x=-2., y=0., speed=speed))
        spec = {'line':[[0,-2],[0,2]],'travel_direction':[1,0]}
        cycle = {'start_s':1.1,'green_end_s':1.9}
        config = dict(upstream_distance_m=20,stationary_speed_mps=.5,min_stopped_s=1.,
                      moving_speed_mps=1.,min_moving_s=.3)
        start,reason,queued = startup_event(track,spec,cycle,config,.1)
        self.assertAlmostEqual(start,1.3)
        self.assertEqual(reason,'measured')
        self.assertTrue(queued)
        start,_,queued = startup_event(track.drop(index=7),spec,cycle,config,.1)
        self.assertIsNone(start)
        self.assertFalse(queued)

    def test_shifted_start_separates_clock_error_from_acceleration_profile(self):
        obs = pd.DataFrame(dict(tick=[1,2,3],speed=[1.,2.,3.]))
        sim = pd.DataFrame(dict(tick=[1,2,3,4],speed=[0.,1.,2.,3.]))
        onset,clock = paired_profiles(obs,sim,1,2,2,1)
        self.assertEqual([b-a for a,b in onset],[0.,0.,0.])
        self.assertEqual([b-a for a,b in clock],[-1.,-1.,-1.])

    def test_position_excludes_other_lane_and_missing_timestamp(self):
        lanes = {'a0':('a',np.array([[0.,0.],[10.,0.]])),
                 'a1':('a',np.array([[0.,3.],[10.,3.]]))}
        obs = pd.DataFrame(dict(trajectory=['x']*3,t=[1,2,3],tick=[1,2,3],
                                x=[2.,3.,4.],y=[0.]*3,speed=[2.]*3))
        sim = pd.DataFrame(dict(trajectory=['x']*2,t=[1,2],tick=[1,2],
                                x=[3.,4.],y=[0.,3.],native_lane=['a0','a1']))
        cfg = dict(position_edges={'P':['a']},
                   position_match=dict(max_lateral_distance_m=1.5,min_runner_up_margin_m=.35,endpoint_guard_m=.35),
                   startup=dict(stationary_speed_mps=.5,post_start_s=3))
        events = pd.DataFrame(columns=['trajectory','observed_start_s'])
        stats,rows = lane_positions(obs,sim,lanes,{'x':['a']},{'x':{'approach':'P','exit_side':'Q'}},cfg,events)
        self.assertEqual(list(rows.status),['paired','different_lane','no_same_tick'])
        self.assertAlmostEqual(stats['coverage'],1/3)
        self.assertAlmostEqual(stats['rmse'],1.)
