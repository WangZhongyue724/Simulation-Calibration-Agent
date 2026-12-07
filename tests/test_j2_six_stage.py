"""End-to-end checks on immutable archived J2 fixtures."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import unittest
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from src.calibration.evaluation.evaluator import INPUTS, evaluate_run
from src.calibration.evaluation.verifier import verify
from src.calibration.evaluation.visualizer import compare


class SixStageTests(unittest.TestCase):
    fixture = ROOT/'outputs/experiments/j2_west_garage/sim/l12_42'

    def setUp(self):
        self.scratch = ROOT/'outputs/evaluation_validation'/f'unit_{uuid4().hex}'
        self.scratch.mkdir(parents=True)
        self.addCleanup(shutil.rmtree,self.scratch)

    def test_same_run_is_deterministic_and_read_only(self):
        def digest(path):
            with path.open('rb') as stream:
                return hashlib.file_digest(stream,'sha256').hexdigest()

        before = {name:digest(self.fixture/name) for name in INPUTS}
        first = evaluate_run(self.fixture,self.scratch/'first')
        second = evaluate_run(self.fixture,self.scratch/'second')
        self.assertTrue(first['verdict']['objective_valid'])
        self.assertEqual(first,second)
        self.assertEqual((self.scratch/'first/eval_summary.json').read_bytes(),
                         (self.scratch/'second/eval_summary.json').read_bytes())
        self.assertEqual(before,{name:digest(self.fixture/name) for name in INPUTS})

    def test_collision_and_unfinished_vehicle_invalidate_objective(self):
        mock = self.scratch/'mock'
        mock.mkdir()
        for name in INPUTS:
            if name!='manifest.json':
                os.link(self.fixture/name,mock/name)
        facts = json.loads((self.fixture/'manifest.json').read_text('utf-8'))
        facts['simulation_checks'].update(collision_events=[[108.8,'S1-308']],completed=309,
                                          unfinished_route_ids=['S1-308'])
        (mock/'manifest.json').write_text(json.dumps(facts),encoding='utf-8')
        summary = evaluate_run(mock,self.scratch/'assessment')
        self.assertFalse(summary['verdict']['hard_gates_passed'])
        self.assertFalse(summary['objective']['valid'])
        self.assertIsNone(summary['verdict']['total_score'])
        self.assertEqual(summary['verdict']['first_failed_stage'],'4_safety_and_alignment')
        reasons = [row['detail'] for row in summary['verdict']['blocking_reasons']]
        self.assertTrue(any('Collision' in reason for reason in reasons))
        self.assertTrue(any('Unfinished' in reason for reason in reasons))
        self.assertEqual(verify([summary],[summary])['decision'],'reject')

    def test_visualizer_refuses_protocol_mismatch_before_plotting(self):
        a,b = self.scratch/'a.json',self.scratch/'b.json'
        for path,digest in [(a,'a'*64),(b,'b'*64)]:
            path.write_text(json.dumps({'meta':{'protocol_sha256':digest}}),encoding='utf-8')
        output = self.scratch/'plots'
        with self.assertRaisesRegex(ValueError,'protocol_sha256'):
            compare(a,b,output)
        self.assertFalse(output.exists())
