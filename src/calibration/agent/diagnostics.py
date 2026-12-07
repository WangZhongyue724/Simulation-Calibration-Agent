"""Read-only structured diagnosis from frozen eval_summary.json and declared CSV artifacts."""
import csv
from dataclasses import asdict, dataclass, field
import json
from pathlib import Path
from statistics import mean
from typing import Any, Mapping, Sequence

from .registry import file_sha256

STAGES_GATED = (
    '1_network_reconstruction',
    '2_demand_and_initial_state',
    '3_signal_timing_inference',
    '4_safety_and_alignment',
)


@dataclass
class DiagnosisReport:
    protocol_sha256: str
    seeds: list[int]
    hard_gates_passed_all_seeds: bool
    stage_gates_passed: dict[str, bool]
    first_failed_stage: str | None
    blocking_reasons: list[dict[str, Any]]
    total_score_mean: float | None
    per_seed_scores: dict[int, float | None]
    gar_max_excess_s: float
    stop_inversions_mean: float | None
    near_stop_lane_match_mean: float | None
    movement_mae_summary: list[dict[str, Any]]
    cross_cycle_vehicles: list[dict[str, Any]]
    lane_discharge_imbalance: list[dict[str, Any]]
    queue_dissipation_tail: list[dict[str, Any]]
    priority: str
    hypotheses: list[dict[str, Any]]
    network_diagnostics: list[dict[str, Any]] = field(default_factory=list)
    signal_diagnostics: list[dict[str, Any]] = field(default_factory=list)
    demand_diagnostics: list[dict[str, Any]] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _read_artifact_csv(summary_path: Path, summary: Mapping[str, Any], key: str) -> list[dict[str, str]]:
    artifacts = summary.get('meta', {}).get('artifacts', {})
    if key not in artifacts:
        return []
    item = artifacts[key]
    csv_path = (summary_path.resolve().parent / item['path']).resolve()
    if not csv_path.exists():
        return []
    if 'sha256' in item and file_sha256(csv_path) != item['sha256']:
        raise ValueError(f'Artifact SHA-256 mismatch for {key}: {csv_path}')
    with csv_path.open('r', encoding='utf-8', newline='') as stream:
        return list(csv.DictReader(stream))


def _safe_float(val: Any) -> float | None:
    if val in (None, '', 'nan', 'NaN'):
        return None
    try:
        return float(val)
    except (TypeError, ValueError):
        return None


def _compute_queue_dissipation_tail(rows: list[dict[str, str]]) -> list[dict[str, Any]]:
    if not rows:
        return []
    by_lane: dict[str, list[tuple[float, float, float]]] = {}
    for row in rows:
        lane = str(row.get('lane', ''))
        t = _safe_float(row.get('time_s'))
        obs = _safe_float(row.get('observed'))
        sim = _safe_float(row.get('simulated'))
        if t is None or obs is None or sim is None:
            continue
        by_lane.setdefault(lane, []).append((t, obs, sim))

    out = []
    for lane, series in sorted(by_lane.items()):
        series.sort(key=lambda x: x[0])
        obs_peak_t, obs_peak_v = max(((t, o) for t, o, _ in series), key=lambda x: x[1])
        sim_peak_t, sim_peak_v = max(((t, s) for t, _, s in series), key=lambda x: x[1])
        obs_clear = next((t for t, o, _ in series if t > obs_peak_t and o <= 0.0), None)
        sim_clear = next((t for t, _, s in series if t > sim_peak_t and s <= 0.0), None)
        obs_dur = round(obs_clear - obs_peak_t, 2) if obs_clear is not None else None
        sim_dur = round(sim_clear - sim_peak_t, 2) if sim_clear is not None else None
        out.append({
            'lane': lane,
            'obs_peak_veh': obs_peak_v,
            'sim_peak_veh': sim_peak_v,
            'obs_peak_t_s': obs_peak_t,
            'sim_peak_t_s': sim_peak_t,
            'obs_clear_t_s': obs_clear,
            'sim_clear_t_s': sim_clear,
            'dissipation_delta_s': round(sim_dur - obs_dur, 2)
            if obs_dur is not None and sim_dur is not None
            else None,
        })
    return out


def _compute_lane_discharge_imbalance(rows: list[dict[str, str]]) -> list[dict[str, Any]]:
    out = []
    for row in rows:
        if row.get('movement') != 'N_to_E' or row.get('lane') == 'all':
            continue
        if str(row.get('right_censored', '')).lower() == 'true':
            continue
        cnt_err = _safe_float(row.get('count_error'))
        hdw_err = _safe_float(row.get('saturation_headway_s_error'))
        first_err = _safe_float(row.get('first_cross_s_error'))
        if cnt_err is not None and (abs(cnt_err) >= 1.0 or (hdw_err is not None and abs(hdw_err) >= 0.2)):
            out.append({
                'movement': 'N_to_E',
                'lane': row.get('lane'),
                'cycle': int(float(row['cycle'])),
                'count_obs': _safe_float(row.get('count_obs')),
                'count_sim': _safe_float(row.get('count_sim')),
                'count_error': cnt_err,
                'first_cross_s_error': first_err,
                'sat_headway_s_error': hdw_err,
            })
    return out


def _network_evidence(summaries):
    evidence = []
    for snapshot in sorted(summaries,key=lambda row: row['meta']['seed']):
        details = snapshot['stages'][STAGES_GATED[0]].get('extended_metrics')
        if not details:
            continue
        continuity = details.get('internal_connection_continuity',{})
        lateral = details.get('lane_centerline_lateral_offset',{})
        flagged = continuity.get('exceeded_via_ids',[])
        evidence.append(dict(
            seed=snapshot['meta']['seed'],
            exceeded_via_ids=flagged,
            flagged_connections={via:continuity.get('connections',{}).get(via) for via in flagged},
            unreachable=details.get('lane_level_static_reachability',{}).get('unreachable',[]),
            lane_count_mismatches=details.get('approach_lane_count_match',{}).get('mismatches',[]),
            lateral_p95_m=lateral.get('overall',{}).get('p95_m'),
            half_lane_width_m=lateral.get('half_lane_width_m'),
            approach_lateral_p95_m={a:row.get('p95_m') for a,row in lateral.get('by_approach',{}).items()},
        ))
    return evidence


def _signal_evidence(summaries):
    rows = []
    for summary in summaries:
        stage = summary['stages'][STAGES_GATED[2]]
        extended = stage.get('extended_metrics')
        seed = summary['meta']['seed']
        if not extended:
            if 'suspected_red_counts' in stage:
                rows.append(dict(seed=seed, evidence_source=stage.get('evidence_source'),
                                 legacy_suspected_red_counts=stage['suspected_red_counts']))
            continue
        for tls, metrics in extended['controllers'].items():
            sync = metrics['phase_onset_sync_offset']
            audit = metrics['red_light_entry_audit']
            clearance = metrics['yellow_and_all_red_clearance_alignment']
            window = metrics['cycle_green_discharge_window_match']
            rows.append(dict(seed=seed, tl_id=tls, evidence=sync.get('evidence'),
                             bias_s=sync.get('bias_s'), unmatched_cycle_count=sync.get('unmatched_cycle_count_any'),
                             synchronization_by_movement=sync.get('by_movement'),
                             non_right_red_entries={side:[e for e in audit.get(side, {}).get('red_entry_details', [])
                                                          if not e['right_turn']] for side in ('observed', 'simulated')},
                             yellow_crossing_difference=clearance.get('yellow_crossing_difference'),
                             all_red_residual_events={side:[e for e in clearance.get(side, {}).get('all_red_intervals', [])
                                                           if e.get('count')] for side in ('observed', 'simulated')},
                             anomalous_coverage_cycles=window.get('anomalous_cycles', [])))
    return rows


def _demand_evidence(summaries):
    result = []
    for summary in summaries:
        stage2 = summary['stages'][STAGES_GATED[1]]
        stage4 = summary['stages'][STAGES_GATED[3]]
        demand, safety = stage2.get('extended_metrics'),stage4.get('extended_metrics')
        seed = summary['meta']['seed']
        if not demand or not safety:
            if 'insertion_delay_p95_s' in stage2:
                result.append(dict(seed=seed,evidence_source='legacy_stage_metrics',
                                   insertion_delay_p95_s=stage2.get('insertion_delay_p95_s'),
                                   initial_overlaps=stage2.get('initial_overlaps'),
                                   collisions=stage4.get('collisions'),teleports=stage4.get('teleports')))
            continue
        insertion = demand['insertion_delay_and_uninserted']
        initial = demand['initial_state_audit']
        composition = demand['vehicle_composition_and_entry_speed']
        legality = safety['collisions_and_teleports']
        result.append(dict(seed=seed,evidence_source='extended_demand_metrics',
                           uninserted_ids=insertion['uninserted_ids'],
                           insertion_delay_p95_s=insertion['p95_s'],high_insertion_delay=insertion['over_threshold'],
                           initial_overlaps=initial['overlap_details'],initial_lane_match_rate=initial['initial_lane_match_rate'],
                           collision_events=legality['collision_events'],teleport_events=legality['teleport_events'],
                           collisions=legality['collisions'],teleports=legality['teleports'],
                           length_bias_m=composition['length_bias_m'],length_p95_bias_m=composition['length_p95_bias_m'],
                           vehicle_class_shares={s:composition[s]['class_shares'] for s in ('observed','simulated')},
                           gate_issues=[g for g in demand['gates']+safety['gates'] if g['status'] in ('FAIL','UNVERIFIED')]))
    return result


def diagnose_seed_summaries(summary_paths: Sequence[Path]) -> DiagnosisReport:
    """Aggregate multi-seed eval_summary.json files into a deterministic diagnosis."""
    paths = [Path(p).resolve() for p in summary_paths]
    if not paths:
        raise ValueError('At least one eval_summary.json path is required')

    summaries = [json.loads(p.read_text('utf-8')) for p in paths]
    proto_hashes = {s['meta']['protocol_sha256'] for s in summaries}
    if len(proto_hashes) != 1:
        raise ValueError(f'Protocol hash mismatch across seed summaries: {proto_hashes}')
    protocol_sha = next(iter(proto_hashes))

    seeds = [int(s['meta']['seed']) for s in summaries]
    hard_gates_all = all(bool(s['verdict']['hard_gates_passed']) for s in summaries)

    stage_gates: dict[str, bool] = {}
    for st in STAGES_GATED:
        stage_gates[st] = all(bool(s['stages'][st].get('hard_gate_passed')) for s in summaries)

    first_failed = next((st for st in STAGES_GATED if not stage_gates[st]), None)
    blocking = []
    for s in summaries:
        for reason in s['verdict'].get('blocking_reasons', []):
            blocking.append({'seed': s['meta']['seed'], **(reason if isinstance(reason, dict) else {'detail': str(reason)})})

    per_seed_scores = {int(s['meta']['seed']): s['verdict']['total_score'] for s in summaries}
    valid_scores = [v for v in per_seed_scores.values() if v is not None]
    score_mean = mean(valid_scores) if len(valid_scores) == len(summaries) else None

    gar_excess_vals = [
        float(s['stages']['1_network_reconstruction'].get('longest_gar_gap_excess_s') or 0.0)
        for s in summaries
    ]
    gar_max_excess = max(gar_excess_vals) if gar_excess_vals else 0.0

    inv_vals = [
        s['stages']['5_behavior_calibration'].get('sequence_inversions', {}).get('stop', {}).get('inversions')
        for s in summaries
    ]
    inv_clean = [float(v) for v in inv_vals if v is not None]
    stop_inversions_mean = mean(inv_clean) if inv_clean else None

    match_vals = [
        s['stages']['5_behavior_calibration'].get('near_stop_lane_match', {}).get('rate')
        for s in summaries
    ]
    match_clean = [float(v) for v in match_vals if v is not None]
    near_match_mean = mean(match_clean) if match_clean else None

    # Movement MAE aggregation
    mov_acc: dict[str, list[float]] = {}
    mov_bias: dict[str, list[float]] = {}
    for s in summaries:
        for mov, stats in s['stages']['5_behavior_calibration'].get('groups', {}).items():
            ee = stats.get('exit_error', {})
            if ee.get('mae') is not None:
                mov_acc.setdefault(mov, []).append(float(ee['mae']))
            if ee.get('bias') is not None:
                mov_bias.setdefault(mov, []).append(float(ee['bias']))

    movement_summary = sorted(
        [
            {
                'movement': mov,
                'exit_mae_mean_s': round(mean(vals), 3),
                'exit_bias_mean_s': round(mean(mov_bias[mov]), 3) if mov in mov_bias else None,
            }
            for mov, vals in mov_acc.items()
        ],
        key=lambda row: row['exit_mae_mean_s'],
        reverse=True,
    )

    # Read representative seed (lowest seed) CSV artifacts for cross-cycle & tail diagnostics
    rep_idx = min(range(len(seeds)), key=lambda i: seeds[i])
    rep_path, rep_sum = paths[rep_idx], summaries[rep_idx]
    vp_rows = _read_artifact_csv(rep_path, rep_sum, 'vehicle_pairs')
    cross_cycle = []
    for row in vp_rows:
        err = _safe_float(row.get('exit_error_s'))
        if err is not None and abs(err) >= 60.0:
            cross_cycle.append({
                'trajectory': row.get('trajectory'),
                'group': row.get('group') or f"{row.get('approach')}_to_{row.get('exit_side')}",
                'exit_error_s': round(err, 2),
                'direction': 'early' if err < 0 else 'late',
                'observed_near_lane': row.get('observed_near_lane'),
                'simulated_near_lane': row.get('simulated_near_lane'),
            })
    cross_cycle.sort(key=lambda r: abs(r['exit_error_s']), reverse=True)

    cm_rows = _read_artifact_csv(rep_path, rep_sum, 'cycle_metrics')
    imbalance = _compute_lane_discharge_imbalance(cm_rows)

    q_rows = _read_artifact_csv(rep_path, rep_sum, 'queue_timeseries')
    dissipation = _compute_queue_dissipation_tail(q_rows)

    # Deterministic priority routing (P0 -> P1 -> P2 -> P3)
    network = _network_evidence(summaries)
    signal = _signal_evidence(summaries)
    demand = _demand_evidence(summaries)
    failed_demand = [row for row in demand if any(
        g['stage'] == (2 if first_failed == STAGES_GATED[1] else 4)
        for g in row.get('gate_issues', []))]
    issues = [row for row in network if row['exceeded_via_ids'] or row['unreachable'] or
              row['lane_count_mismatches'] or (row['half_lane_width_m'] is not None and
              any(gap is not None and gap > row['half_lane_width_m'] for gap in
                  [row['lateral_p95_m'], *row['approach_lateral_p95_m'].values()]))]
    hypotheses: list[dict[str, Any]] = []
    if issues and (hard_gates_all or first_failed == STAGES_GATED[0]):
        priority = 'P1_NETWORK_EVIDENCE_REVIEW' if hard_gates_all else 'P0_NETWORK_EVIDENCE_REVIEW'
        hypotheses.append(dict(rank=1, param_id=None, action_type='escalate_manual',
            rationale='Inspect extended network evidence for internal gaps, lane reachability or lateral alignment.',
            network_evidence=issues))
    elif not hard_gates_all and first_failed in (STAGES_GATED[1], STAGES_GATED[3]) and failed_demand:
        priority = 'P0_DEMAND_OR_RUN_EVIDENCE_REVIEW'
        hypotheses.append(dict(rank=1,param_id=None,action_type='escalate_manual',
            rationale='Trace missing or delayed insertions, initial placement, and abnormal SUMO events before calibration.',
            demand_evidence=failed_demand))
    elif not hard_gates_all:
        priority = 'P0_HARD_GATE_REPAIR'
        if first_failed == '1_network_reconstruction' and gar_max_excess > 2.0:
            hypotheses.append({
                'rank': 1,
                'param_id': 'gar_lane12_keep_clear',
                'proposed_value': False,
                'action_type': 'single_factor_repair',
                'rationale': f'Stage 1 failed: GAR net gap excess persisted {gar_max_excess:.1f}s (>2.0s gate).',
            })
        else:
            hypotheses.append({
                'rank': 1,
                'param_id': None,
                'action_type': 'escalate_manual',
                'rationale': f'Stage {first_failed} hard gate failed; inspect blocking_reasons before BO.',
            })
    else:
        n_to_e_cc = [c for c in cross_cycle if c['group'] == 'N_to_E']
        has_both_early_late = any(c['direction'] == 'early' for c in n_to_e_cc) and any(
            c['direction'] == 'late' for c in n_to_e_cc
        )
        high_inversions = stop_inversions_mean is not None and stop_inversions_mean >= 70.0
        if has_both_early_late or high_inversions:
            priority = 'P1_STRUCTURAL_ISOLATION'
            hypotheses.append({
                'rank': 1,
                'param_id': 'dual_left_lane_change_lock',
                'proposed_value': 'full_approach_locked',
                'action_type': 'single_factor_repair',
                'rationale': (
                    f'Opposite-sign N_to_E cross-cycle jumps or high stop-line inversions '
                    f'({stop_inversions_mean:.1f} pairs) indicate parallel-lane overtaking.'
                ),
            })
        elif any(item['count_error'] is not None and item['count_error'] >= 1.0 for item in imbalance):
            priority = 'P2_BEHAVIOR_BO'
            hypotheses.append({
                'rank': 1,
                'param_ids': ['cf_accel', 'cf_tau'],
                'action_type': 'bo_batch',
                'rationale': (
                    'Stages 1-4 pass and lane order is aligned, while N_to_E exhibits systematic '
                    'excess cycle discharge / fast saturation headway.'
                ),
            })
        else:
            priority = 'P3_CONDITIONAL_RESIDUAL'
            hypotheses.append({
                'rank': 1,
                'param_id': 'jm_drive_after_yellow_ns_through',
                'proposed_value': 2.8,
                'action_type': 'single_factor_repair',
                'rationale': (
                    f'Residual cross-cycle cases ({len(cross_cycle)}) remain after core BO; '
                    'evaluate conditional group rules with strict regression guards.'
                ),
            })

    return DiagnosisReport(
        protocol_sha256=protocol_sha,
        seeds=seeds,
        hard_gates_passed_all_seeds=hard_gates_all,
        stage_gates_passed=stage_gates,
        first_failed_stage=first_failed,
        blocking_reasons=blocking,
        total_score_mean=score_mean,
        per_seed_scores=per_seed_scores,
        gar_max_excess_s=gar_max_excess,
        stop_inversions_mean=stop_inversions_mean,
        near_stop_lane_match_mean=near_match_mean,
        movement_mae_summary=movement_summary,
        cross_cycle_vehicles=cross_cycle,
        lane_discharge_imbalance=imbalance,
        queue_dissipation_tail=dissipation,
        priority=priority,
        hypotheses=hypotheses,
        network_diagnostics=network,
        signal_diagnostics=signal,
        demand_diagnostics=demand,
    )
