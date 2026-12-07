"""Traffic-input and runtime gate tests using synthetic frames and the archived baseline."""

import importlib.util
import json
from pathlib import Path
import shutil
import unittest
from uuid import uuid4

import pandas as pd

from src.calibration.agent.diagnostics import diagnose_seed_summaries
from src.calibration.evaluation.demand_metrics import (
    AFTER_STOP, FULL, evaluate_demand_and_validity,
)
from src.calibration.evaluation.evaluator import evaluate_run

ROOT = Path(__file__).resolve().parents[1]
NETWORK = """<net>
<edge id="a"><lane id="a_0" index="0" length="20" shape="-2,0 18,0"/></edge>
<edge id="z"><lane id="z_0" index="0" length="10" shape="18,0 28,0"/></edge>
<connection from="a" to="z" fromLane="0" toLane="0" dir="s"/>
</net>"""
REFERENCE = dict(arrival_window_s=[0,120], completion_horizon_s=130,
                 entry_sections={'A':['x',0,1,-2,2]}, exit_sections={'Z':['x',20,1,-2,2]},
                 approach_edges={'A':['a']}, exit_edges={'Z':['z']},
                 stoplines={'A':{'line':[[10,-2],[10,2]],'travel_direction':[1,0]}})


def trajectories(samples):
    return pd.DataFrame([(i,t,x,0.,3.,lane) for i,t,x,lane in samples],
                        columns=['trajectory','t','x','y','speed','native_lane'])


def workspace_fixture(test):
    path = ROOT/'outputs/evaluation_validation'/f'unit_demand_{uuid4().hex}'
    path.mkdir(parents=True)
    test.addCleanup(shutil.rmtree,path)
    return path


class DemandMetricTests(unittest.TestCase):
    def setUp(self):
        self.path = workspace_fixture(self)
        self.net = self.path/'net.xml'
        self.net.write_text(NETWORK,encoding='utf-8')
        self.routes = self.path/'routes.xml'

    def inputs(self, rows, samples):
        vehicles = ''.join(f'<vehicle id="{i}" type="car" route="r" depart="{t}" departLane="0" departPos="{pos}"/>'
                           for i,t,pos in rows)
        self.routes.write_text('<routes><vType id="car" length="4" width="2" vClass="passenger"/>'
                               '<route id="r" edges="a z"/>'+vehicles+'</routes>',encoding='utf-8')
        cohort = pd.DataFrame([dict(trajectory=i,approach='A',exit_side='Z',entry_time_s=t,
                                    input_source='initial_snapshot' if t==0 else 'boundary_crossing',
                                    length_m=4.,sumo_vclass='passenger') for i,t,_ in rows])
        return dict(trajectories=trajectories(samples),cohort=cohort)

    def test_static_overlap_and_downstream_first_frame(self):
        obs = self.inputs([('lead',0,8),('follow',0,6),('clipped',1,15),('cross',60,0)],
            [('lead',0,6,'a_0'),('follow',0,4,'a_0'),
             ('clipped',1,12,'a_0'),('clipped',1.1,13,'a_0'),
             ('cross',59.95,-1,'a_0'),('cross',60.05,1,'a_0')])
        report = evaluate_demand_and_validity(self.net,self.routes,obs,reference_config=REFERENCE)
        a = report['transport_input_consistency']
        self.assertTrue(report['static_only'])
        self.assertEqual(a['identity_and_turn_audit']['turn_coverage'],1.)
        self.assertEqual(a['initial_state_audit']['initial_overlaps'],1)
        self.assertAlmostEqual(a['initial_state_audit']['overlap_details'][0]['same_lane_bumper_gap_m'],-2.)
        self.assertEqual(a['initial_state_audit']['initial_lane_match_rate'],1.)
        self.assertEqual(a['initial_state_audit']['mae_m'],0.)
        cover = a['entry_section_full_crossing_coverage']['observed']
        self.assertEqual(cover['by_category'][AFTER_STOP],1)
        self.assertEqual(cover['by_category'][FULL],1)
        self.assertEqual(cover['coverage_rate'],.5)
        self.assertEqual([v['observed'] for v in a['approach_turn_arrival_counts']['total']['bins']],[0,1])
        self.assertIsNone(a['approach_turn_arrival_counts']['total']['simulated'])

    def test_gap_never_becomes_complete_crossing(self):
        obs = self.inputs([('gapped',5,1)],[('gapped',4.8,-1,'a_0'),('gapped',5.2,1,'a_0')])
        result = evaluate_demand_and_validity(self.net,self.routes,obs,reference_config=REFERENCE)
        a = result['transport_input_consistency']['entry_section_full_crossing_coverage']['observed']
        self.assertEqual(a['complete_crossings'],0)
        self.assertIsNone(result['run_validity']['collisions_and_teleports'].get('collisions'))

    def test_shared_checkpoint_keeps_original_entry_coverage_separate(self):
        obs = self.inputs([('v',5,0)],[('v',4.9,-1,'a_0'),('v',5,1,'a_0'),
                                        ('v',5.1,3,'a_0'),('v',5.2,5,'a_0')])
        sim = trajectories([('v',5.2,3,'a_0'),('v',5.3,5,'a_0')])
        ref = {**REFERENCE,'common_checkpoints':{'A':{'section':['x',4,1,-2,2]}}}
        result = evaluate_demand_and_validity(self.net,self.routes,obs,dict(trajectories=sim),ref)
        a = result['transport_input_consistency']
        self.assertEqual(a['entry_section_full_crossing_coverage']['paired_complete_crossings'],0)
        self.assertEqual(a['common_checkpoint_crossings']['paired_total'],1)
        self.assertAlmostEqual(a['common_checkpoint_crossings']['by_approach'][0]['time_error_s']['bias'],.1)

    def test_explicit_delay_collision_teleport_and_missing_vehicle(self):
        obs = self.inputs([('late',5,0),('missing',6,0),('normal',7,0)],
            [(i,t-.05,-1,'a_0') for i,t in [('late',5),('missing',6),('normal',7)]]+
            [(i,t+.05,1,'a_0') for i,t in [('late',5),('missing',6),('normal',7)]])
        sim = trajectories([('late',8,0,'a_0'),('normal',7,0,'a_0'),
                            ('late',10.9,19,'z_0'),('late',11,21,'z_0'),
                            ('normal',11.9,19,'z_0'),('normal',12,21,'z_0')])
        trips,log = self.path/'tripinfo.xml',self.path/'run.log'
        trips.write_text('<tripinfos><tripinfo id="late" depart="8" arrival="20" departSpeed="3"/>'
                         '<tripinfo id="normal" depart="7" arrival="21" departSpeed="3"/></tripinfos>',encoding='utf-8')
        log.write_text("Warning: Teleporting vehicle 'late'; collision with vehicle 'normal', time=9.0.\n"
                       "Warning: Vehicle 'late' ends teleporting, time=9.1.\n",encoding='utf-8')
        run = dict(trajectories=sim,tripinfo_path=trips,log_path=log,
                   checks=dict(command=['sumo'],collision_events=[[9.,'late'],[9.,'normal']],
                               teleport_events=[[9.,'late']]))
        report = evaluate_demand_and_validity(self.net,self.routes,obs,run,REFERENCE)
        delay = report['transport_input_consistency']['insertion_delay_and_uninserted']
        self.assertEqual(delay['max_s'],3.)
        self.assertGreater(delay['p95_s'],1.)
        self.assertEqual(delay['uninserted_ids'],['missing'])
        self.assertEqual(delay['over_threshold'][0]['trajectory'],'late')
        safety = report['run_validity']['collisions_and_teleports']
        self.assertEqual((safety['collisions'],safety['teleports']),(1,1))
        self.assertEqual(safety['collision_events'][0]['vehicle_ids'],['late','normal'])
        self.assertEqual(safety['teleport_events'][0]['time_s'],9.)
        complete = report['run_validity']['vehicle_completion_rate']
        self.assertEqual(complete['raw_expected_exit_crossings'],2)
        self.assertEqual(complete['completed_ids'],['normal'])
        self.assertAlmostEqual(complete['completion_rate'],1/3)
        self.assertIn('teleported',complete['abnormal_or_unfinished'][0]['reasons'])
        gates = {x['metric']:x['status'] for x in report['gates']}
        for key in ('insertion_delay_p95_s','uninserted_vehicles','collisions','teleports','completion_rate'):
            self.assertEqual(gates[key],'FAIL')

    def test_missing_safety_evidence_is_not_zero(self):
        obs = self.inputs([('v',5,0)],[('v',4.95,-1,'a_0'),('v',5.05,1,'a_0')])
        report = evaluate_demand_and_validity(self.net,self.routes,obs,dict(trajectories=obs['trajectories']),REFERENCE)
        safe = report['run_validity']['collisions_and_teleports']
        self.assertIsNone(safe['collisions'])
        self.assertIsNone(safe['teleports'])
        self.assertIsNone(report['run_validity']['vehicle_completion_rate']['completion_rate'])

    def test_corridor_registered_internal_injection(self):
        obs = self.inputs([('v',5,0)],[('v',4.95,-1,'a_0'),('v',5.05,1,'a_0')])
        report = evaluate_demand_and_validity(self.net,self.routes,obs,
            reference_config={**REFERENCE,'corridor_internal_entry_edges':['a']})
        corridor = report['transport_input_consistency']['corridor_internal_boundary_audit']
        self.assertTrue(corridor['applicable'])
        self.assertEqual(corridor['injected_vehicles'],[dict(trajectory='v',internal_entry_edge='a')])


@unittest.skipUnless(importlib.util.find_spec('matplotlib'),'matplotlib missing')
class DemandEndToEndTests(unittest.TestCase):
    def test_archived_baseline_and_read_only_plotting(self):
        from src.calibration.evaluation.plot_demand_metrics import render
        run = ROOT/'outputs/evaluation_validation/j2_gar00_keepclear_20261127/candidate/seed42/simulation'
        if not (run/'simulation.fcd.xml').is_file():
            self.skipTest('Archived current development baseline not installed')
        destination = workspace_fixture(self)
        result = evaluate_run(run,destination/'evaluation')
        old = json.loads((run.parent/'evaluation/eval_summary.json').read_text('utf-8'))
        self.assertEqual(result['verdict'],old['verdict'])
        self.assertEqual(result['meta']['protocol_sha256'],old['meta']['protocol_sha256'])
        stage2,stage4 = '2_demand_and_initial_state','4_safety_and_alignment'
        for name in (stage2,stage4):
            self.assertEqual({k:v for k,v in result['stages'][name].items() if k!='extended_metrics'},
                             old['stages'][name])
        a,b = (result['stages'][name]['extended_metrics'] for name in (stage2,stage4))
        self.assertEqual(a['identity_and_turn_audit']['turn_coverage'],1.)
        self.assertEqual(a['entry_section_full_crossing_coverage']['observed']['complete_crossings'],260)
        self.assertEqual(b['vehicle_completion_rate']['normal_completed_count'],310)
        self.assertEqual(a['insertion_delay_and_uninserted']['uninserted_count'],0)
        source = destination/'evaluation/eval_summary.json'
        previous = source.read_bytes()
        diagnosis = diagnose_seed_summaries([source])
        self.assertEqual(diagnosis.demand_diagnostics[0]['uninserted_ids'],[])
        files = render(source,destination/'plots')
        self.assertEqual(len([p for p in files if p.suffix=='.png']),5)
        self.assertTrue((destination/'plots/demand_and_validity_metrics.json').is_file())
        self.assertEqual(source.read_bytes(),previous)
