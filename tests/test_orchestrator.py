"""Unit and replay tests for the parameter registry, diagnostics, and S0-S6 orchestrator."""
import json
from pathlib import Path
import shutil
import sys
import unittest
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.calibration.agent import (
    ActionProposal,
    CalibrationOrchestrator,
    OrchestratorConfig,
    RegistryViolation,
    State,
    diagnose_seed_summaries,
    load_registry,
)
from src.calibration.agent.orchestrator import TrialResult, discover_summaries
from src.calibration.evaluation.evaluator import PROTOCOL, load_protocol


class OrchestratorTests(unittest.TestCase):
    v20_dir = ROOT / 'outputs/evaluation_validation/j2_six_stage_20261126_release/v20'
    v21_dir = ROOT / 'outputs/evaluation_validation/j2_six_stage_20261126_release/v21'
    v22_dir = ROOT / 'outputs/evaluation_validation/j2_v22_n_in_20261126'
    v23_dir = ROOT / 'outputs/evaluation_validation/j2_v23_full_dual_left_20261126'
    bo_lock_dir = ROOT / 'outputs/evaluation_validation/j2_v23_gp_bo_20261126/locked_recheck'

    def setUp(self):
        self.scratch = ROOT / 'outputs/evaluation_validation' / f'unit_orch_{uuid4().hex}'
        self.scratch.mkdir(parents=True)
        self.addCleanup(shutil.rmtree, self.scratch)
        _, self.proto_sha = load_protocol(PROTOCOL)
        self.registry = load_registry(expected_protocol_sha256=self.proto_sha)

    def test_registry_guards_redlines_conflicts_gates_and_bounds(self):
        all_pass = {
            '1_network_reconstruction': True,
            '2_demand_and_initial_state': True,
            '3_signal_timing_inference': True,
            '4_safety_and_alignment': True,
        }
        stage1_fail = {**all_pass, '1_network_reconstruction': False}

        # Forbidden action blocked
        with self.assertRaisesRegex(RegistryViolation, 'Forbidden'):
            self.registry.validate_action('per_vehicle_id_behavior_threshold', {'cf_accel': 2.2}, all_pass)

        # Conflict policy blocked
        with self.assertRaisesRegex(RegistryViolation, 'conflict'):
            self.registry.validate_action(
                'single_factor_repair',
                {'north_lane3_low_speed_lc_suppression': True},
                all_pass,
                action_id='north_lane3_permanent_ban',
            )

        # Stage gate blocks BO when Stage 1 fails
        with self.assertRaisesRegex(RegistryViolation, 'Stage gate'):
            self.registry.validate_action('bo_batch', {'cf_accel': [2.0, 2.6]}, stage1_fail)

        # Fixed parameter blocked
        with self.assertRaisesRegex(RegistryViolation, 'fixed_after_audit'):
            self.registry.validate_action('bo_batch', {'cf_decel': [4.0, 5.0]}, all_pass)

        # Single factor repair rejects 2 simultaneous params
        with self.assertRaisesRegex(RegistryViolation, 'exactly 1'):
            self.registry.validate_action(
                'single_factor_repair',
                {'gar_lane12_keep_clear': False, 'dual_left_lane_change_lock': 'full_approach_locked'},
                all_pass,
            )

        # Out of bounds blocked
        with self.assertRaisesRegex(RegistryViolation, 'exceeds registry bounds'):
            self.registry.validate_action('bo_batch', {'cf_accel': [1.2, 2.6]}, all_pass)

        # Valid BO action succeeds and duplicate fingerprint is blocked
        fp = self.registry.validate_action('bo_batch', {'cf_accel': [2.0, 2.6], 'cf_tau': [1.0, 1.4]}, all_pass)
        with self.assertRaisesRegex(RegistryViolation, 'Duplicate rejected'):
            self.registry.validate_action(
                'bo_batch',
                {'cf_accel': [2.0, 2.6], 'cf_tau': [1.0, 1.4]},
                all_pass,
                failed_fingerprints=[fp],
            )

    def test_diagnosis_routes_v20_v21_v23_accurately(self):
        d20 = diagnose_seed_summaries(discover_summaries(self.v20_dir))
        self.assertFalse(d20.hard_gates_passed_all_seeds)
        self.assertEqual(d20.first_failed_stage, '1_network_reconstruction')
        self.assertEqual(d20.priority, 'P0_HARD_GATE_REPAIR')
        self.assertGreater(d20.gar_max_excess_s, 15.0)

        d21 = diagnose_seed_summaries(discover_summaries(self.v21_dir))
        self.assertTrue(d21.hard_gates_passed_all_seeds)
        self.assertEqual(d21.priority, 'P1_STRUCTURAL_ISOLATION')
        self.assertGreaterEqual(d21.stop_inversions_mean, 75.0)

        d23 = diagnose_seed_summaries(discover_summaries(self.v23_dir))
        self.assertTrue(d23.hard_gates_passed_all_seeds)
        self.assertEqual(d23.priority, 'P2_BEHAVIOR_BO')
        self.assertAlmostEqual(d23.total_score_mean, 0.44723, places=4)
        self.assertTrue(len(d23.queue_dissipation_tail) > 0)

    def test_full_s0_to_s6_replay_rollback_promote_and_lock(self):
        v21_sums = tuple(discover_summaries(self.v21_dir))
        v22_sums = tuple(discover_summaries(self.v22_dir))
        v23_sums = tuple(discover_summaries(self.v23_dir))
        bo_sums = tuple(discover_summaries(self.bo_lock_dir))

        script = [
            (
                ActionProposal(
                    action_type='single_factor_repair',
                    params={'dual_left_lane_change_lock': 'n_in_only'},
                    rationale='Test partial lock (expected rollback).',
                    budget_cost_sims=3,
                ),
                v22_sums,
                3,
            ),
            (
                ActionProposal(
                    action_type='single_factor_repair',
                    params={'dual_left_lane_change_lock': 'full_approach_locked'},
                    rationale='Test full dual-left lock (expected promote).',
                    budget_cost_sims=3,
                ),
                v23_sums,
                3,
            ),
            (
                ActionProposal(
                    action_type='bo_batch',
                    params={'cf_accel': [2.0, 2.6], 'cf_tau': [1.0, 1.4]},
                    rationale='Run coupled longitudinal GP-BO (expected promote).',
                    budget_cost_sims=15,
                ),
                bo_sums,
                15,
            ),
        ]

        class ScriptedPolicy:
            def __init__(self):
                self.idx = 0

            def propose(self, diagnosis, registry, failed_fingerprints, remaining_sims):
                if self.idx >= len(script):
                    return None
                prop = script[self.idx][0]
                self.idx += 1
                return prop

        class ReplayExecutor:
            def __init__(self):
                self.idx = 0

            def execute(self, proposal, baseline_summaries, trial_dir, protocol_path):
                trial_dir.mkdir(parents=True, exist_ok=False)
                _, sums, sims = script[self.idx]
                self.idx += 1
                return TrialResult(trial_id=trial_dir.name, summary_paths=sums, simulations_run=sims)

        out_dir = self.scratch / 'orch_replay'
        orch = CalibrationOrchestrator(
            baseline_summaries=v21_sums,
            output_dir=out_dir,
            config=OrchestratorConfig(max_rounds=5, max_total_simulations=30),
            policy=ScriptedPolicy(),
            executor=ReplayExecutor(),
        )
        result = orch.run()

        self.assertEqual(orch.state, State.DONE)
        self.assertEqual(result['lock']['rounds_completed'], 3)
        self.assertEqual(result['lock']['total_simulations_used'], 21)
        self.assertTrue(result['lock']['promoted_over_initial_baseline'])
        self.assertAlmostEqual(result['lock']['total_score_mean'], 0.37333, places=4)
        self.assertEqual(result['holdout_status']['status'], 'blocked_unregistered_holdout')
        self.assertTrue((out_dir / 'candidate_lock.json').exists())
        self.assertTrue((out_dir / 'holdout_status.json').exists())

        events = [json.loads(line)['event'] for line in (out_dir / 'orchestrator_ledger.jsonl').read_text('utf-8').splitlines()]
        self.assertIn('S0_INIT_AUDIT', events)
        self.assertIn('S5b_ROLLBACK', events)
        self.assertEqual(events.count('S5a_PROMOTE'), 2)
        self.assertIn('S6_LOCK_AND_HOLDOUT', events)


if __name__ == '__main__':
    unittest.main()
