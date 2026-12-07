"""Synthetic and archived-run checks for the signal-timing diagnostics."""
import importlib.util
import json
from pathlib import Path
import shutil
import sys
import unittest
from uuid import uuid4
import xml.etree.ElementTree as ET

import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.calibration.evaluation.evaluator import STAGES, evaluate_run
from src.calibration.evaluation.plot_signal_metrics import render as render_signal
from src.calibration.evaluation.signal_metrics import (
    aggregate_cycles, evaluate_signal_timing, gate_cycle, strict_failures,
)
from src.calibration.evaluation.signal_trajectories import Timeline, internal_clearance, red_audit

SIGNAL_NET = """<net>
<edge id="in0" to="j"><lane id="in0_0" index="0" length="30" shape="-30,0 0,0"/></edge>
<edge id="in1" to="j"><lane id="in1_0" index="0" length="30" shape="-30,3 0,3"/></edge>
<edge id=":j_0" function="internal"><lane id=":j_0_0" index="0" length="4" shape="0,0 4,0"/></edge>
<edge id=":j_1" function="internal"><lane id=":j_1_0" index="0" length="4" shape="0,3 4,3"/></edge>
<edge id="out0" from="j"><lane id="out0_0" index="0" length="30" shape="4,0 34,0"/></edge>
<edge id="out1" from="j"><lane id="out1_0" index="0" length="30" shape="4,3 34,3"/></edge>
<junction id="j" intLanes=":j_0_0 :j_1_0" shape="0,0 4,0 4,3 0,3">
  <request index="0" response="00" foes="10"/>
  <request index="1" response="00" foes="10"/>
</junction>
<connection from="in0" to="out0" fromLane="0" toLane="0" via=":j_0_0" tl="signal" linkIndex="0" dir="s"/>
<connection from="in1" to="out1" fromLane="0" toLane="0" via=":j_1_0" tl="signal" linkIndex="1" dir="s"/>
<tlLogic id="signal" type="static" programID="P0" offset="0">
  <phase duration="10" state="GG"/>
</tlLogic>
</net>"""


def side(first=None, last=None, start=None, count=0, onset=False, end=False, censored=False):
    return dict(first_cross_s=first, last_cross_s=last, first_start_s=start,
                crossing_count=count, onset_eligible=onset, end_eligible=end,
                end_censored=censored)


class SignalStaticTests(unittest.TestCase):
    def setUp(self):
        self.tmp = ROOT/'outputs/evaluation_validation'/f'unit_signal_{uuid4().hex}'
        self.tmp.mkdir(parents=True)
        self.addCleanup(shutil.rmtree, self.tmp)
        self.net = self.tmp/'signal.net.xml'
        self.net.write_text(SIGNAL_NET, encoding='utf-8')
        self.reference = {
            'tl_id': 'signal',
            'onset_sync_bias_threshold_s': 1.0,
            'discharge_window_coverage_threshold': .95,
            'allow_non_right_rlr_sim': 0,
            'rtor_rules': [],
            'expected_links': [
                {'from': 'in0', 'to': 'out0', 'fromLane': '0', 'toLane': '0', 'linkIndex': 0},
                {'from': 'in1', 'to': 'out1', 'fromLane': '0', 'toLane': '0', 'linkIndex': 1},
            ],
            'plan': {
                'program_kind': 'repeating_cycle', 'program_period_s': 10, 'cycle_s': 10,
                'phases': [dict(state='GG', duration_s=10)],
                'evidence_source': 'official_signal_timing_plan',
                'uncertainty': dict(note='synthetic'),
            },
        }

    def test_simultaneous_protected_green_is_counted_per_second(self):
        report = evaluate_signal_timing(self.net, reference_config=self.reference)
        conflict = report['protected_phase_conflict_steps']
        self.assertEqual(conflict['status'], 'measured')
        self.assertGreater(conflict['conflict_steps'], 0)
        self.assertEqual(conflict['conflicting_phase_count'], 1)
        self.assertEqual(conflict['details'][0]['conflict_seconds'], list(range(10)))
        self.assertEqual(report['lane_to_signal_group_mapping']['match_rate'], 1.0)
        self.assertEqual(report['static_only'], True)
        self.assertTrue(strict_failures(report))

        tree = ET.parse(self.net)
        tree.getroot().find("tlLogic[@id='signal']/phase").set('state', 'Gr')
        tree.write(self.net)
        clean = evaluate_signal_timing(self.net, reference_config=self.reference)
        self.assertEqual(clean['protected_phase_conflict_steps']['conflict_steps'], 0)

    def test_link_index_mapping_mismatch_reduces_match_rate(self):
        reference = json.loads(json.dumps(self.reference))
        reference['expected_links'][0]['linkIndex'] = 1
        reference['expected_links'][1]['linkIndex'] = 0
        report = evaluate_signal_timing(self.net, reference_config=reference)
        mapping = report['lane_to_signal_group_mapping']
        self.assertLess(mapping['match_rate'], 1.0)
        self.assertGreater(mapping['mismatch_count'], 0)
        self.assertTrue(any('reference_link_index_mismatch' in row['reasons']
                            for row in mapping['mismatches']))

    def test_plan_duration_mismatch_is_reported(self):
        reference = json.loads(json.dumps(self.reference))
        reference['plan']['phases'][0]['duration_s'] = 9
        report = evaluate_signal_timing(self.net, reference_config=reference)
        plan = report['signal_plan_structure_alignment']
        self.assertEqual(plan['status'], 'mismatch')
        self.assertTrue(plan['phase_order_matched'])
        self.assertTrue(plan['phase_count_matched'])
        self.assertEqual(plan['measured_phase_count'], 1)
        self.assertEqual(plan['expected_phase_count'], 1)
        self.assertAlmostEqual(plan['phase_duration_errors'][0]['error_s'], 1.0)


class SignalGatingTests(unittest.TestCase):
    def test_onset_and_end_nulls_do_not_pollute_paired_statistics(self):
        valid = gate_cycle(
            dict(movement='M', cycle=1),
            {'observed': side(first=10., last=20., start=9., count=2, onset=True, end=True),
             'simulated': side(first=10.5, last=20.4, start=9.3, count=2, onset=True, end=True)},
        )
        self.assertAlmostEqual(valid['onset_offset_s'], .5)
        self.assertAlmostEqual(valid['end_offset_s'], .4)
        self.assertAlmostEqual(valid['startup_offset_s'], .3)

        no_queue = gate_cycle(
            dict(movement='M', cycle=2),
            {'observed': side(first=31., last=31., count=1),
             'simulated': side(first=31.2, last=31.2, count=1)},
        )
        self.assertIsNone(no_queue['onset_offset_s'])
        self.assertEqual(no_queue['onset_reason'], 'no_initial_queue')
        self.assertIsNone(no_queue['end_offset_s'])
        self.assertEqual(no_queue['end_reason'], 'undersaturated_early_clear')

        one_side = gate_cycle(
            dict(movement='M', cycle=3),
            {'observed': side(first=51., last=60., start=50., count=2, onset=True, end=True),
             'simulated': side(first=51.2, last=61., count=2)},
        )
        self.assertIsNone(one_side['onset_offset_s'])
        self.assertEqual(one_side['onset_reason'], 'unmatched_cycle')
        self.assertIsNone(one_side['end_offset_s'])
        self.assertEqual(one_side['end_reason'], 'unmatched_cycle')

        empty = gate_cycle(
            dict(movement='M', cycle=4),
            {'observed': side(count=0), 'simulated': side(count=0)},
        )
        self.assertEqual(empty['onset_reason'], 'empty_cycle')
        self.assertEqual(empty['end_reason'], 'empty_cycle')

        summary = aggregate_cycles([valid, no_queue, one_side, empty])
        self.assertEqual(summary['eligible_cycles'], 1)
        self.assertEqual(summary['total_cycles'], 4)
        self.assertEqual(summary['unmatched_cycle_count'], 1)
        self.assertAlmostEqual(summary['bias_s'], .5)
        self.assertAlmostEqual(summary['mae_s'], .5)
        self.assertEqual(summary['cycle_unit'], 'movement_cycle_window')
        self.assertEqual(summary['end']['eligible_cycles'], 1)

    def test_unverified_undersaturated_status_when_no_paired_cycle(self):
        row = gate_cycle(
            dict(movement='M', cycle=1),
            {'observed': side(first=10., count=1),
             'simulated': side(first=10., count=1)},
        )
        summary = aggregate_cycles([row])
        self.assertEqual(summary['eligible_cycles'], 0)
        self.assertEqual(summary['status'], 'unverified_undersaturated')
        self.assertIsNone(summary['bias_s'])
        self.assertIsNone(summary['mae_s'])


class SignalDynamicBoundaryTests(unittest.TestCase):
    def test_red_audit_separates_non_right_and_right_turn_entries(self):
        events = [
            dict(trajectory='a', t_s=1., lamp='red', right_turn=False, rtor=False,
                 movement='M', indexes=[0]),
            dict(trajectory='b', t_s=2., lamp='red', right_turn=True, rtor=True,
                 movement='M', indexes=[0]),
            dict(trajectory='c', t_s=3., lamp='red', right_turn=True, rtor=False,
                 movement='M', indexes=[0]),
            dict(trajectory='d', t_s=4., lamp='yellow', right_turn=False, rtor=False,
                 movement='M', indexes=[0]),
        ]
        audit = red_audit(events)
        self.assertEqual(audit['non_right_red_entries'], 1)
        self.assertEqual(audit['rtor_entries'], 2)
        self.assertEqual(audit['permitted_rtor_entries'], 1)
        self.assertEqual(audit['unauthorized_right_red_entries'], 1)
        self.assertEqual(len(audit['non_right_red_entry_details']), 1)
        self.assertEqual(len(audit['rtor_entry_details']), 2)
        self.assertEqual(audit['total_crossings'], 4)

    def test_all_red_residual_vehicle_is_detected_on_internal_connection(self):
        net = ET.fromstring(SIGNAL_NET)
        junctions = {'j': net.find("junction[@id='j']")}
        options = {'M': [dict(parent='j', via=':j_0_0', index=0)]}
        observed = pd.DataFrame([('obs-car', 9.0, 2.0, 1.5, 0.0, 'obs-lane')],
                                columns=['trajectory', 't', 'x', 'y', 'speed', 'native_lane'])
        simulated = pd.DataFrame([('sim-car', 9.0, 2.0, 1.5, 0.0, ':j_0_0')],
                                 columns=['trajectory', 't', 'x', 'y', 'speed', 'native_lane'])
        timeline = Timeline([(0., 5., 'G'), (5., 7., 'y'), (7., 9., 'r'), (9., 12., 'G')])
        result = internal_clearance(
            net, options, junctions,
            dict(observed=observed, simulated=simulated),
            dict(observed=timeline, simulated=timeline), 12., .051,
        )
        self.assertEqual(result['observed']['all_red_residual_vehicles'], 1)
        self.assertEqual(result['observed']['max_residual_vehicles'], 1)
        self.assertEqual(result['observed']['evidence_source'], 'junction_polygon_front_position_proxy')
        self.assertEqual(result['simulated']['all_red_residual_vehicles'], 1)
        self.assertEqual(result['simulated']['max_residual_vehicles'], 1)
        self.assertEqual(result['simulated']['evidence_source'], 'internal_simulation_lanes')
        self.assertEqual(result['simulated']['all_red_intervals'][0]['vehicle_ids'], ['sim-car'])


@unittest.skipUnless(importlib.util.find_spec('matplotlib'), 'matplotlib is not installed')
class SignalEndToEndTests(unittest.TestCase):
    run_dir = ROOT/'outputs/evaluation_validation/j2_v23_full_dual_left_20261126/seed42/sim'
    old_summary = ROOT/'outputs/evaluation_validation/j2_v23_full_dual_left_20261126/seed42/evaluation/eval_summary.json'

    def setUp(self):
        if not self.run_dir.is_dir():
            self.skipTest('J2 v23 baseline run is unavailable')
        self.tmp = ROOT/'outputs/evaluation_validation'/f'unit_signal_e2e_{uuid4().hex}'
        self.tmp.mkdir(parents=True)
        self.addCleanup(shutil.rmtree, self.tmp)

    def test_v23_baseline_metrics_and_plots(self):
        summary = evaluate_run(self.run_dir, self.tmp/'evaluation')
        stage = summary['stages'][STAGES[2]]
        self.assertIn('extended_metrics', stage)
        extended = stage['extended_metrics']
        self.assertTrue(extended['controllers'])
        controller_id = sorted(extended['controllers'])[0]
        controller = extended['controllers'][controller_id]
        self.assertEqual(controller['protected_phase_conflict_steps']['conflict_steps'], 0)
        self.assertEqual(controller['lane_to_signal_group_mapping']['match_rate'], 1.0)
        self.assertEqual(controller['signal_plan_structure_alignment']['status'], 'matched')

        sync = controller['phase_onset_sync_offset']
        self.assertGreater(sync['total_cycles'], 0)
        self.assertGreater(sync['eligible_cycles'], 0)
        self.assertIsNotNone(sync['bias_s'])
        self.assertEqual(sync['cycle_unit'], 'movement_cycle_window')
        self.assertIn('unmatched_cycle_count', sync)

        red = controller['red_light_entry_audit']
        self.assertEqual(red['simulated']['non_right_red_entries'], 0)
        self.assertGreaterEqual(red['observed']['rtor_entries'],
                                red['observed']['permitted_rtor_entries'])
        self.assertEqual(len(red['observed']['non_right_red_entry_details']),
                         red['observed']['non_right_red_entries'])

        clearance = controller['yellow_and_all_red_clearance_alignment']
        self.assertIsNotNone(clearance['simulated']['all_red_residual_vehicles'])
        self.assertEqual(clearance['simulated']['evidence_source'], 'internal_simulation_lanes')
        self.assertIsNotNone(clearance['observed']['all_red_residual_vehicles'])

        coverage = controller['cycle_green_discharge_window_match']
        self.assertGreater(coverage['observed']['eligible'], 0)
        self.assertEqual(coverage['threshold'], .95)
        self.assertEqual(coverage['cycle_unit'], 'movement_cycle_window')
        self.assertFalse(extended['corridor_offset_alignment_error']['applicable'])

        old = json.loads(self.old_summary.read_text('utf-8'))['stages'][STAGES[2]]
        for key, value in old.items():
            if key == 'extended_metrics':
                continue
            self.assertEqual(stage[key], value)

        files = render_signal(self.tmp/'evaluation/eval_summary.json', self.tmp/'plots')
        names = {path.name for path in files}
        self.assertTrue({'01_signal_phase_timeline.png', '02_signal_cycle_sync_offset.png',
                         '03_signal_entry_clearance_audit.png', '04_signal_discharge_coverage.png',
                         'j2_signal_timing_4panel.png', 'signal_timing_metrics.json'} <= names)
        payload = json.loads((self.tmp/'plots/signal_timing_metrics.json').read_text('utf-8'))
        self.assertEqual(payload['controller_id'], controller_id)
        self.assertEqual(payload['metrics']['phase_onset_sync_offset']['cycle_unit'],
                         'movement_cycle_window')


if __name__ == '__main__':
    unittest.main()
