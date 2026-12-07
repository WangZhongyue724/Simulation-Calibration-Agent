"""Synthetic and archived-run checks for the supplemental network diagnostics."""
import json
from pathlib import Path
import shutil
import sys
import unittest
from uuid import uuid4
import xml.etree.ElementTree as ET

import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from src.calibration.evaluation import extractors as ex
from src.calibration.evaluation.evaluator import PROTOCOL, evaluate_run, load_protocol
from src.calibration.evaluation.network_metrics import (
    DEFAULT_REFERENCE, evaluate_network_reconstruction, historical_stopline_check, load_reference,
)
from src.calibration.agent.diagnostics import diagnose_seed_summaries
from src.calibration.param_search import exact_replay

NETWORK = """<net>
<edge id="in"><lane id="in_0" index="0" length="30" shape="-30,0 0,0"/>
<lane id="in_1" index="1" length="30" shape="-30,3 0,3"/></edge>
<edge id=":turn" function="internal"><lane id=":turn_0" index="0" length="4" shape="0,3 4,3"/></edge>
<edge id="out"><lane id="out_0" index="0" length="30" shape="4,3 34,3"/></edge>
<connection from="in" to="out" fromLane="1" toLane="0" via=":turn_0" tl="signal" linkIndex="0"/>
<connection from=":turn" to="out" fromLane="0" toLane="0"/>
</net>"""


class NetworkMetricsTests(unittest.TestCase):
    archive = ROOT/'outputs/archive/four_approaches_green_onset_trial/sim'
    current = ROOT/'outputs/evaluation_validation/j2_residual_followup_20261126/north_local_speed_gain/seed42'

    def test_historical_stopline_review_is_cycle_based_and_evidence_gated(self):
        import numpy as np
        ref = dict(line=[[0,-1],[0,4]], evidence_source='registered_historical_aerial',
                   observed_red_windows=[[5*i,5*i+2] for i in range(5)],
                   red_window_evidence_source='direct_observed_lamp_state',
                   observed_lane_codes=[1,2],exclude_exit_sides=['right'])
        cfg,_ = load_reference(DEFAULT_REFERENCE)
        policy = cfg['stopline_validation']
        people = {i:dict(approach='A',exit_side='B') for i in ('a','b','follower')}
        tracks = pd.DataFrame([(ident,(50*i+j)/10, x,y,0,lane) for i in range(5) for j in range(20)
                               for ident,x,y,lane in [('a',-0.8,0,1),('b',-0.8,3,2),('follower',-9,0,1)]],
                              columns=['trajectory','t','x','y','speed','lane'])
        def check(reference=ref):
            return historical_stopline_check(tracks,people,'A',reference,np.array([1,0]),policy,.1)
        result=check()
        self.assertEqual(result['status'],'pass')
        self.assertEqual(len(result['samples']),10)
        self.assertEqual(result['lanes']['1']['median_abs_gap_m'],.8)
        tracks.loc[tracks.trajectory.isin(['a','b']),'x']=2.0
        result=check()
        self.assertEqual(result['status'],'review_required')
        self.assertEqual(result['candidate_shift_downstream_m'],2.0)
        self.assertEqual(ref['line'],[[0,-1],[0,4]])
        tracks.loc[tracks.trajectory.isin(['a','b']),'x']=-2.0
        self.assertIsNone(check()['candidate_line'])
        self.assertEqual(check({**ref,'red_window_evidence_source':'model'})['reason'],
                         'missing_verified_red_windows')

    def setUp(self):
        self.tmp = ROOT/'outputs/evaluation_validation'/f'unit_network_{uuid4().hex}'
        self.tmp.mkdir(parents=True)
        self.addCleanup(shutil.rmtree,self.tmp)
        self.net = self.tmp/'test.net.xml'
        self.net.write_text(NETWORK,encoding='utf-8')
        self.reference = {
            'expected_lane_counts':{'incoming':{'edge':'in','section':['x',-10,1,-1,4],
                                                 'count':2,'evidence_source':'historical'}},
            'reachability_checks':[{'id':'turn','edges':['in','out'],'start_lane':'in_0'}],
            'split_direct_checks':{'split':[['in_1','out_0']]},
            'stopline_references':{'A':{'edge':'in','evaluation_line':[[0,-.5],[0,3.5]],
                                        'observed_red_windows':[[0,3.5]]}},
            'turn_bay_references':{'turn':{'lanes':['in_1'],'ref_length_m':None}},
            'gap_excess_threshold_s':2, 'gap_excess_threshold_m':8,
            'parallel_queue_movements':{'A_to_B':['in','out']},
        }
        self.cohort = pd.DataFrame([dict(trajectory=i,length_m=4,approach='A',exit_side='B')
                                    for i in ('front','back')])

    def obs_data(self, samples=None):
        data = {'cohort':self.cohort,'routes':{i:['in','out'] for i in ('front','back')}}
        if samples is not None:
            data['trajectories'] = samples
        return data

    def test_static_reference_and_availability(self):
        result = evaluate_network_reconstruction(self.net,self.obs_data(),reference_config=self.reference)
        self.assertEqual(result['approach_lane_count_match']['match_rate'],1)
        self.assertEqual(result['lane_level_static_reachability']['lane_reachability_rate'],1)
        self.assertEqual(result['lane_level_static_reachability']['split_direct_reachability']['split']['rate'],1)
        self.assertEqual(result['turn_bay_length_error']['bays']['turn']['sim_length_m'],30)
        self.assertIsNone(result['turn_bay_length_error']['bays']['turn']['ref_length_m'])
        self.assertEqual(result['internal_connection_continuity']['status'],'not_evaluated_static_preflight')
        self.assertFalse(result['adjacent_intersection_spacing_error']['applicable'])
        missing = evaluate_network_reconstruction(self.net,self.obs_data(),reference_config=self.tmp/'missing.json')
        self.assertEqual(missing['reference']['status'],'missing')
        self.assertIsNone(missing['approach_lane_count_match']['match_rate'])

    def test_directional_permissions_and_deleted_lane(self):
        tree = ET.parse(self.net)
        edge = tree.getroot().find("edge[@id='in']")
        lane = edge.find("lane[@index='0']")
        lane.set('changeLeft','authority')
        tree.write(self.net)
        outcome = evaluate_network_reconstruction(self.net,self.obs_data(),reference_config=self.reference)
        section = outcome['lane_level_static_reachability']
        self.assertLess(section['lane_reachability_rate'],1)
        self.assertEqual(section['route_coverage'],1)
        self.assertEqual(section['unreachable'][0]['blocked_pair'],['in','out'])
        edge.remove(lane)
        tree.write(self.net)
        outcome = evaluate_network_reconstruction(self.net,self.obs_data(),reference_config=self.reference)
        self.assertLess(outcome['approach_lane_count_match']['match_rate'],1)

    def test_dynamic_gaps_keep_moving_pairs_without_flagging_them(self):
        def samples(back_x, speed, lanes):
            return pd.DataFrame([(ident,t,x,3,speed,lane) for t in (k/10 for k in range(21))
                                 for ident,x,lane in [('back',back_x,lanes[0]),('front',8,lanes[1])]],
                                columns=['trajectory','t','x','y','speed','lane'])
        observed = samples(-1,0,('turn','turn'))
        candidate = samples(-12,0.51,('in_1','out_0'))
        outcome = evaluate_network_reconstruction(self.net,self.obs_data(observed),candidate,self.reference)
        report = outcome['internal_connection_continuity']
        self.assertEqual(report['total_connections'],1)
        self.assertEqual(report['max_physical_bumper_gap_m']['simulated'],16)
        self.assertIsNone(report['longest_gap_excess_s'])
        self.assertEqual(report['exceeded_via_ids'],[])
        candidate['speed'] = 0
        outcome = evaluate_network_reconstruction(self.net,self.obs_data(observed),candidate,self.reference)
        self.assertGreaterEqual(outcome['internal_connection_continuity']['longest_gap_excess_s'],2)
        self.assertEqual(outcome['internal_connection_continuity']['exceeded_via_ids'],[':turn_0'])
        self.assertEqual(outcome['stopline_and_section_offset']['approaches']['A']['evidence_source'],
                         'observed_queue_head_p10')

    def test_observed_queue_columns_are_not_collapsed_to_model_lanes(self):
        samples = pd.DataFrame([('front',0,-1,3,0,'one'),('back',0,-3,0,0,'two')],
                               columns=['trajectory','t','x','y','speed','lane'])
        simulation = samples.assign(lane='in_1',y=3)
        phase = pd.DataFrame({'state':['r'],'time_s':[0]})
        result = evaluate_network_reconstruction(self.net,self.obs_data(samples),
                    {'trajectories':simulation,'signals':phase},self.reference)
        section = result['parallel_queue_columns_consistency']['movements']['A_to_B']
        self.assertEqual((section['obs_columns'],section['sim_columns'],section['matched']),(2,1,False))

    def test_archived_run_and_generic_preflight(self):
        rules,_ = load_protocol()
        observed = ex.read_observed(self.archive/'post_entry_observed_trajectories.csv',
                                    rules['observation']['origin_unix_ms'])
        cohort = pd.read_csv(self.archive/'complete_cohort.csv')
        data = {'trajectories':observed,'cohort':cohort,'routes':ex.routes(self.archive/'complete_cohort.rou.xml')}
        static = evaluate_network_reconstruction(ROOT/'configs/network/j2.net.xml',
                                                 observed,reference_config=DEFAULT_REFERENCE)
        self.assertGreater(static['lane_centerline_lateral_offset']['overall']['n'],0)
        fcd = ex.read_simulation(self.archive/'simulation.fcd.xml',rules['step_s'],None)
        output = evaluate_network_reconstruction(self.archive/'diagnostic.net.xml',data,fcd,DEFAULT_REFERENCE)
        self.assertGreater(output['internal_connection_continuity']['total_connections'],0)
        self.assertGreater(output['lane_level_static_reachability']['checked'],0)

    def test_full_evaluation_preserves_existing_results_and_feeds_agent(self):
        old = json.loads((self.current/'evaluation/eval_summary.json').read_text('utf-8'))
        new = evaluate_run(self.current/'simulation',self.tmp/'evaluation')
        original = new['stages']['1_network_reconstruction'].copy()
        extension = original.pop('extended_metrics')
        self.assertEqual(original,old['stages']['1_network_reconstruction'])
        self.assertEqual(new['verdict'],old['verdict'])
        self.assertEqual(new['meta']['protocol_sha256'],old['meta']['protocol_sha256'])
        self.assertEqual(new['meta']['artifacts'],old['meta']['artifacts'])
        self.assertEqual(extension['approach_lane_count_match']['match_rate'],1)
        self.assertEqual(extension['lane_level_static_reachability']['lane_reachability_rate'],1)
        path = self.tmp/'evaluation/eval_summary.json'
        self.assertEqual(exact_replay({'objective_valid':True,'summary':path},old),[])
        self.assertTrue(diagnose_seed_summaries([path]).network_diagnostics)
        self.assertFalse(diagnose_seed_summaries([self.current/'evaluation/eval_summary.json']).network_diagnostics)

    def test_strict_is_opt_in_and_missing_references_fail_closed(self):
        report = evaluate_run(self.current/'simulation',self.tmp/'strict',network_ref=self.tmp/'missing.json',
                              strict_network_gates=True)
        self.assertEqual(report['verdict']['first_failed_stage'],'1_network_reconstruction')
        self.assertIsNone(report['verdict']['total_score'])
        self.assertFalse(report['objective']['valid'])
        self.assertTrue(any('lane counts' in row['detail'] for row in report['verdict']['blocking_reasons']))
        self.assertEqual(load_protocol(PROTOCOL)[1],
                         '4c346e8b3a23979276d24a43ce938e628911e5c6ecc25c1b1a7fc196a46448bf')


if __name__=='__main__':
    unittest.main()
