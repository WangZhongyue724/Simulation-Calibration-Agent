"""Finite-state-machine calibration orchestrator with strict registry and verifier guards."""
import argparse
from dataclasses import asdict, dataclass, field
from enum import Enum
import json
from pathlib import Path
from typing import Any, Callable, Mapping, Protocol, Sequence
import sys

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from src.calibration.evaluation.evaluator import PROTOCOL, load_protocol
from src.calibration.evaluation.verifier import read as read_summary, verify
from src.calibration.evaluation.visualizer import compare as render_compare
from src.calibration.agent.diagnostics import DiagnosisReport, diagnose_seed_summaries
from src.calibration.agent.registry import (
    DEFAULT_REGISTRY,
    ParameterRegistry,
    RegistryViolation,
    action_fingerprint,
    file_sha256,
    load_registry,
)


class State(str, Enum):
    INIT_AUDIT = 'S0_INIT_AUDIT'
    DIAGNOSE = 'S1_DIAGNOSE'
    ROUTE_ACTION = 'S2_ROUTE_ACTION'
    EXECUTE_TRIAL = 'S3_EXECUTE_TRIAL'
    VERIFY_AND_DECIDE = 'S4_VERIFY_AND_DECIDE'
    PROMOTE = 'S5a_PROMOTE'
    ROLLBACK = 'S5b_ROLLBACK'
    LOCK_AND_HOLDOUT = 'S6_LOCK_AND_HOLDOUT'
    ABORTED = 'ABORTED'
    DONE = 'DONE'


@dataclass(frozen=True)
class OrchestratorConfig:
    max_rounds: int = 6
    max_total_simulations: int = 36
    max_consecutive_rejections: int = 3
    min_relative_improvement: float = 0.005
    plateau_patience: int = 2
    render_final_visuals: bool = False
    holdout_registered: bool = False


@dataclass(frozen=True)
class ActionProposal:
    action_type: str
    params: Mapping[str, Any]
    rationale: str
    action_id: str | None = None
    budget_cost_sims: int = 3


@dataclass(frozen=True)
class TrialResult:
    trial_id: str
    summary_paths: tuple[Path, ...]
    simulations_run: int
    metadata: Mapping[str, Any] = field(default_factory=dict)


class ActionPolicy(Protocol):
    def propose(
        self,
        diagnosis: DiagnosisReport,
        registry: ParameterRegistry,
        failed_fingerprints: Sequence[str],
        remaining_sims: int,
    ) -> ActionProposal | None: ...


class TrialExecutor(Protocol):
    def execute(
        self,
        proposal: ActionProposal,
        baseline_summaries: Sequence[Path],
        trial_dir: Path,
        protocol_path: Path,
    ) -> TrialResult: ...


class DeterministicRulePolicy:
    """Default zero-LLM routing policy implementing the P0 -> P1 -> P2 -> P3 precedence."""

    def propose(
        self,
        diagnosis: DiagnosisReport,
        registry: ParameterRegistry,
        failed_fingerprints: Sequence[str],
        remaining_sims: int,
    ) -> ActionProposal | None:
        seed_count = max(1, len(diagnosis.seeds))
        candidates: list[ActionProposal] = []

        if diagnosis.priority == 'P0_HARD_GATE_REPAIR':
            if diagnosis.first_failed_stage == '1_network_reconstruction' and diagnosis.gar_max_excess_s > 2.0:
                candidates.append(
                    ActionProposal(
                        action_type='single_factor_repair',
                        params={'gar_lane12_keep_clear': False},
                        rationale=f'Stage 1 GAR net gap excess {diagnosis.gar_max_excess_s:.1f}s exceeds 2.0s gate.',
                        budget_cost_sims=seed_count,
                    )
                )
        elif diagnosis.priority == 'P1_STRUCTURAL_ISOLATION':
            candidates.append(
                ActionProposal(
                    action_type='single_factor_repair',
                    params={'dual_left_lane_change_lock': 'full_approach_locked'},
                    rationale='Parallel-lane overtaking detected via stop-line inversions and opposite-sign cross-cycle jumps.',
                    budget_cost_sims=seed_count,
                )
            )
        elif diagnosis.priority == 'P2_BEHAVIOR_BO':
            bo_params = {
                pid: list(registry.get_param(pid)['bounds'])
                for pid in registry.bo_coupling_group('longitudinal_discharge_core')
            }
            candidates.append(
                ActionProposal(
                    action_type='bo_batch',
                    params=bo_params,
                    rationale='Stages 1-4 pass; optimize coupled longitudinal discharge parameters via GP-BO.',
                    budget_cost_sims=min(remaining_sims, seed_count * 5),
                )
            )
        elif diagnosis.priority == 'P3_CONDITIONAL_RESIDUAL':
            candidates.append(
                ActionProposal(
                    action_type='single_factor_repair',
                    params={'jm_drive_after_yellow_ns_through': 2.8},
                    rationale='Test conditional yellow response rule on remaining cross-cycle through vehicles.',
                    budget_cost_sims=seed_count,
                )
            )
            candidates.append(
                ActionProposal(
                    action_type='single_factor_repair',
                    params={'north_lane3_low_speed_lc_suppression': True},
                    rationale='Test local low-speed lane-change suppression on north through lane 3.',
                    budget_cost_sims=seed_count,
                )
            )

        for prop in candidates:
            if prop.budget_cost_sims > remaining_sims:
                continue
            try:
                registry.validate_action(
                    action_type=prop.action_type,
                    params=prop.params,
                    stage_gates_passed=diagnosis.stage_gates_passed,
                    failed_fingerprints=failed_fingerprints,
                    action_id=prop.action_id,
                )
                return prop
            except RegistryViolation:
                continue
        return None


class DryRunExecutor:
    """Safe zero-simulation executor that echoes baseline summaries for audit dry-runs."""

    def execute(
        self,
        proposal: ActionProposal,
        baseline_summaries: Sequence[Path],
        trial_dir: Path,
        protocol_path: Path,
    ) -> TrialResult:
        trial_dir.mkdir(parents=True, exist_ok=False)
        (trial_dir / 'dry_run_action.json').write_text(
            json.dumps(asdict(proposal), indent=2, ensure_ascii=False),
            encoding='utf-8',
        )
        return TrialResult(
            trial_id=trial_dir.name,
            summary_paths=tuple(Path(p).resolve() for p in baseline_summaries),
            simulations_run=0,
            metadata={'dry_run': True},
        )


class CalibrationOrchestrator:
    """Implements S0 -> S1 -> S2 -> S3 -> S4 -> S5a/S5b -> S6 calibration state machine."""

    def __init__(
        self,
        baseline_summaries: Sequence[Path],
        output_dir: Path,
        protocol_path: Path = PROTOCOL,
        registry_path: Path = DEFAULT_REGISTRY,
        config: OrchestratorConfig | None = None,
        policy: ActionPolicy | None = None,
        executor: TrialExecutor | None = None,
    ):
        self.initial_baseline = tuple(Path(p).resolve() for p in baseline_summaries)
        self.current_best = self.initial_baseline
        self.output_dir = Path(output_dir).resolve()
        self.protocol_path = Path(protocol_path).resolve()
        self.registry_path = Path(registry_path).resolve()
        self.config = config or OrchestratorConfig()
        self.policy: ActionPolicy = policy or DeterministicRulePolicy()
        self.executor: TrialExecutor = executor or DryRunExecutor()

        self.state = State.INIT_AUDIT
        self.protocol_sha256 = ''
        self.registry: ParameterRegistry | None = None
        self.budget_used = 0
        self.round_idx = 0
        self.consecutive_rejections = 0
        self.plateau_count = 0
        self.failed_fingerprints: list[str] = []
        self.stop_reason = ''
        self.ledger_path = self.output_dir / 'orchestrator_ledger.jsonl'

    def _append_ledger(self, record: Mapping[str, Any]) -> None:
        with self.ledger_path.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(dict(record), ensure_ascii=False, allow_nan=False) + '\n')

    def _init_audit(self) -> None:
        self.state = State.INIT_AUDIT
        if self.output_dir.exists():
            raise FileExistsError(f'Output directory already exists (never overwrite): {self.output_dir}')
        if not self.initial_baseline:
            raise ValueError('Baseline summaries list cannot be empty')

        _, proto_sha = load_protocol(self.protocol_path)
        self.protocol_sha256 = proto_sha
        self.registry = load_registry(self.registry_path, expected_protocol_sha256=proto_sha)

        for path in self.initial_baseline:
            if not path.exists():
                raise FileNotFoundError(f'Missing baseline eval_summary.json: {path}')
            summary = read_summary(path)
            if summary['meta']['protocol_sha256'] != proto_sha:
                raise ValueError(f'Baseline protocol_sha256 mismatch: {path}')

        self.output_dir.mkdir(parents=True, exist_ok=False)
        self._append_ledger({
            'event': State.INIT_AUDIT.value,
            'protocol_sha256': self.protocol_sha256,
            'registry_sha256': self.registry.sha256,
            'baseline_summaries': [str(p) for p in self.initial_baseline],
            'holdout_registered': self.config.holdout_registered,
            'config': asdict(self.config),
        })

    def _check_stop_conditions(self) -> str | None:
        if self.round_idx >= self.config.max_rounds:
            return f'max_rounds_reached ({self.config.max_rounds})'
        if self.budget_used >= self.config.max_total_simulations:
            return f'budget_exhausted ({self.budget_used}/{self.config.max_total_simulations})'
        if self.consecutive_rejections >= self.config.max_consecutive_rejections:
            return f'consecutive_rejections_limit ({self.consecutive_rejections})'
        if self.plateau_count >= self.config.plateau_patience:
            return f'improvement_plateau ({self.plateau_count} rounds below {self.config.min_relative_improvement:.1%})'
        return None

    def _lock_and_holdout(self) -> dict[str, Any]:
        self.state = State.LOCK_AND_HOLDOUT
        assert self.registry is not None

        final_diag = diagnose_seed_summaries(self.current_best)
        lock = {
            'status': 'locked_development_candidate',
            'stop_reason': self.stop_reason,
            'protocol_sha256': self.protocol_sha256,
            'registry_sha256': self.registry.sha256,
            'rounds_completed': self.round_idx,
            'total_simulations_used': self.budget_used,
            'promoted_over_initial_baseline': self.current_best != self.initial_baseline,
            'total_score_mean': final_diag.total_score_mean,
            'per_seed_scores': final_diag.per_seed_scores,
            'seed_summaries': {
                str(read_summary(p)['meta']['seed']): {'path': str(p), 'sha256': file_sha256(p)}
                for p in self.current_best
            },
        }
        (self.output_dir / 'candidate_lock.json').write_text(
            json.dumps(lock, indent=2, ensure_ascii=False),
            encoding='utf-8',
        )

        visual_manifest = None
        if self.config.render_final_visuals and self.current_best != self.initial_baseline:
            vis_dir = self.output_dir / 'final_visual_compare'
            visual_manifest = render_compare(self.initial_baseline[0], self.current_best[0], vis_dir)

        holdout_status = {
            'status': 'ready_for_single_evaluation' if self.config.holdout_registered else 'blocked_unregistered_holdout',
            'candidate_lock_sha256': file_sha256(self.output_dir / 'candidate_lock.json'),
            'independent_holdout_consumed': False,
            'independent_evaluation_runs': 0,
            'reason': (
                'Holdout registered; ready for single locked evaluation.'
                if self.config.holdout_registered
                else 'No pinned non-overlapping holdout protocol and runnable scene registered.'
            ),
        }
        (self.output_dir / 'holdout_status.json').write_text(
            json.dumps(holdout_status, indent=2, ensure_ascii=False),
            encoding='utf-8',
        )

        self._append_ledger({
            'event': State.LOCK_AND_HOLDOUT.value,
            'stop_reason': self.stop_reason,
            'candidate_lock': lock,
            'holdout_status': holdout_status['status'],
            'visual_manifest_generated': visual_manifest is not None,
        })
        self.state = State.DONE
        return {'lock': lock, 'holdout_status': holdout_status, 'final_diagnosis': final_diag.to_dict()}

    def run(self) -> dict[str, Any]:
        """Run the full S0 -> S6 autonomous calibration loop."""
        self._init_audit()
        assert self.registry is not None

        while True:
            stop = self._check_stop_conditions()
            if stop:
                self.stop_reason = stop
                break

            # S1: DIAGNOSE
            self.state = State.DIAGNOSE
            diagnosis = diagnose_seed_summaries(self.current_best)
            self._append_ledger({
                'event': State.DIAGNOSE.value,
                'round': self.round_idx + 1,
                'priority': diagnosis.priority,
                'first_failed_stage': diagnosis.first_failed_stage,
                'total_score_mean': diagnosis.total_score_mean,
                'cross_cycle_count': len(diagnosis.cross_cycle_vehicles),
            })

            # S2: ROUTE_ACTION
            self.state = State.ROUTE_ACTION
            remaining = self.config.max_total_simulations - self.budget_used
            proposal = self.policy.propose(diagnosis, self.registry, self.failed_fingerprints, remaining)
            if proposal is None:
                self.stop_reason = 'no_compliant_action_remaining'
                break

            try:
                fp = self.registry.validate_action(
                    action_type=proposal.action_type,
                    params=proposal.params,
                    stage_gates_passed=diagnosis.stage_gates_passed,
                    failed_fingerprints=self.failed_fingerprints,
                    action_id=proposal.action_id,
                )
            except RegistryViolation as exc:
                self._append_ledger({
                    'event': 'POLICY_VIOLATION_BLOCKED',
                    'round': self.round_idx + 1,
                    'proposal': asdict(proposal),
                    'error': str(exc),
                })
                self.consecutive_rejections += 1
                self.failed_fingerprints.append(action_fingerprint(proposal.action_type, proposal.params))
                continue

            if proposal.budget_cost_sims > remaining:
                self.stop_reason = f'insufficient_remaining_budget ({remaining} < {proposal.budget_cost_sims})'
                break

            # S3: EXECUTE_TRIAL
            self.round_idx += 1
            self.state = State.EXECUTE_TRIAL
            trial_dir = self.output_dir / f'round_{self.round_idx:02d}_{proposal.action_type}'
            trial = self.executor.execute(proposal, self.current_best, trial_dir, self.protocol_path)
            self.budget_used += trial.simulations_run
            self._append_ledger({
                'event': State.EXECUTE_TRIAL.value,
                'round': self.round_idx,
                'trial_id': trial.trial_id,
                'fingerprint': fp,
                'proposal': asdict(proposal),
                'simulations_run': trial.simulations_run,
                'budget_used': self.budget_used,
            })

            # S4: VERIFY_AND_DECIDE
            self.state = State.VERIFY_AND_DECIDE
            base_sums = [read_summary(p) for p in self.current_best]
            cand_sums = [read_summary(p) for p in trial.summary_paths]
            verdict = verify(base_sums, cand_sums)

            cand_all_valid = all(
                bool(s['verdict']['hard_gates_passed']) and bool(s['verdict']['objective_valid'])
                for s in cand_sums
            )
            base_had_valid = all(bool(s['verdict']['objective_valid']) for s in base_sums)
            mean_imp = verdict.get('mean_score_improvement')
            accepted_dev = (
                verdict['decision'] != 'reject'
                and cand_all_valid
                and (not base_had_valid or (mean_imp is not None and mean_imp > 0))
            )

            # S5a / S5b: PROMOTE or ROLLBACK
            if accepted_dev:
                self.state = State.PROMOTE
                old_score = diagnosis.total_score_mean
                self.current_best = tuple(Path(p).resolve() for p in trial.summary_paths)
                self.consecutive_rejections = 0
                if old_score and mean_imp is not None:
                    rel_imp = mean_imp / old_score
                    if rel_imp < self.config.min_relative_improvement:
                        self.plateau_count += 1
                    else:
                        self.plateau_count = 0
                self._append_ledger({
                    'event': State.PROMOTE.value,
                    'round': self.round_idx,
                    'trial_id': trial.trial_id,
                    'fingerprint': fp,
                    'verdict_decision': verdict['decision'],
                    'mean_score_improvement': mean_imp,
                    'new_best_summaries': [str(p) for p in self.current_best],
                })
            else:
                self.state = State.ROLLBACK
                self.consecutive_rejections += 1
                self.failed_fingerprints.append(fp)
                self._append_ledger({
                    'event': State.ROLLBACK.value,
                    'round': self.round_idx,
                    'trial_id': trial.trial_id,
                    'fingerprint': fp,
                    'verdict_decision': verdict['decision'],
                    'reasons': verdict.get('reasons', []),
                    'consecutive_rejections': self.consecutive_rejections,
                })

            if trial.metadata.get('dry_run'):
                self.stop_reason = 'dry_run_single_cycle_complete'
                break

        return self._lock_and_holdout()


def discover_summaries(directory: Path) -> list[Path]:
    root = Path(directory).resolve()
    found = sorted(root.glob('seed*/evaluation/eval_summary.json'))
    if not found:
        found = sorted(root.glob('seed*/eval_summary.json'))
    if not found:
        raise FileNotFoundError(f'No seed eval_summary.json found under {root}')
    return found


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline-dir', type=Path, required=True, help='Directory containing seed*/eval_summary.json')
    parser.add_argument('--output', type=Path, help='Isolated new output directory for orchestrator run')
    parser.add_argument('--protocol', type=Path, default=PROTOCOL)
    parser.add_argument('--registry', type=Path, default=DEFAULT_REGISTRY)
    parser.add_argument('--max-rounds', type=int, default=6)
    parser.add_argument('--max-sims', type=int, default=36)
    parser.add_argument('--diagnose-only', action='store_true')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()

    summaries = discover_summaries(args.baseline_dir)
    if args.diagnose_only:
        report = diagnose_seed_summaries(summaries)
        print(json.dumps(report.to_dict(), indent=2, ensure_ascii=False))
        return

    if not args.output:
        parser.error('--output is required unless --diagnose-only is specified')

    cfg = OrchestratorConfig(max_rounds=args.max_rounds, max_total_simulations=args.max_sims)
    orch = CalibrationOrchestrator(
        baseline_summaries=summaries,
        output_dir=args.output,
        protocol_path=args.protocol,
        registry_path=args.registry,
        config=cfg,
        executor=DryRunExecutor(),
    )
    result = orch.run()
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
