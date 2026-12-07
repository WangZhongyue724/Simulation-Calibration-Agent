"""Compare gate and lane-change trials using the same vehicles and exit gates."""
import argparse
from itertools import combinations
import json
from pathlib import Path

import numpy as np
import pandas as pd

from compare_four_approaches import ROOT, gate
import sys

_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration/evaluation'))

from evaluate import crossing, read_fcd
from plots import plt

SECTIONS = (280., 225., 174., 147.4)


def north_section(y):
    return gate(('y', y, -1, -30, -11 if y == 280 else 2))


def crossing_times(samples, north, exits):
    groups = samples.sort_values('t').groupby('trajectory')
    return pd.DataFrame([
        {'trajectory': car.trajectory, 'exit_s': crossing(groups.get_group(car.trajectory), exits[car.exit_side]),
         **{str(y): crossing(groups.get_group(car.trajectory), north_section(y)) for y in SECTIONS}}
        for car in north.itertuples()
    ]).set_index('trajectory')


def compare(baseline, trial, sensitivity, output):
    output.mkdir(parents=True, exist_ok=True)
    scenarios = {'baseline_280': baseline, 'upstream_310': trial, **sensitivity}
    meta = json.loads((trial / 'manifest.json').read_text('utf-8'))
    cohort = pd.read_csv(trial / 'complete_cohort.csv')
    observed = pd.read_csv(trial / 'post_entry_observed_trajectories.csv')
    observed['t'] = (observed.global_time - meta['simulation_time_origin_unix_ms']) / 1000
    north = cohort[cohort.approach == 'N']
    north_left = north.loc[north.exit_side == 'E', 'trajectory']
    later_ids = north.loc[north.input_source != 'initial_snapshot', 'trajectory']
    exits = {side: gate(spec['exit']) for side, spec in meta['gates'].items()}
    obs = crossing_times(observed, north, exits)
    mouth_lanes = (observed[observed.y.between(147.4, 153.)].sort_values('t')
                   .drop_duplicates('trajectory').set_index('trajectory').lane_id)
    if obs.exit_s.isna().any() or obs.loc[later_ids, '280.0'].isna().any():
        raise ValueError('Missing observed crossings on the common evaluation sections')

    results, checkpoints, delays = {}, [], []
    clocks = (baseline / 'candidate_tls_timeline.csv').read_bytes()
    actual_signals = pd.read_csv(baseline / 'actual_signal_states.csv').set_index('time_s').state
    for label, folder in scenarios.items():
        data = pd.read_csv(folder / 'complete_cohort.csv')
        fields = ['trajectory', 'approach', 'exit_side', 'input_source']
        if not data[fields].sort_values('trajectory').reset_index(drop=True).equals(
                cohort[fields].sort_values('trajectory').reset_index(drop=True)):
            raise ValueError(f'Vehicle cohort changed in {label}')
        if (folder / 'candidate_tls_timeline.csv').read_bytes() != clocks:
            raise ValueError(f'Signal timeline changed in {label}')
        signal = pd.read_csv(folder / 'actual_signal_states.csv').set_index('time_s').state
        common_steps = actual_signals.index.intersection(signal.index)
        if common_steps.empty or not signal.loc[common_steps].equals(actual_signals.loc[common_steps]):
            raise ValueError(f'Applied signal states changed in {label}')
        model = json.loads((folder / 'manifest.json').read_text('utf-8'))
        if any(spec['exit'] != meta['gates'][side]['exit'] for side, spec in model['gates'].items()):
            raise ValueError(f'An exit gate changed in {label}')
        checks = model['simulation_checks']
        if checks['collision_events'] or checks['teleport_events'] or checks['completed'] != len(cohort):
            raise ValueError(f'Unsafe or incomplete run: {label}')
        simulated, _ = read_fcd(folder / 'simulation.fcd.xml')
        if set(simulated.trajectory) != set(cohort.trajectory):
            raise ValueError(f'FCD cohort changed in {label}')
        sim = crossing_times(simulated, north, exits)
        if sim.exit_s.isna().any():
            raise ValueError(f'Missing simulated north exit in {label}')
        results[label] = sim
        inputs = pd.read_csv(folder / 'input_state_audit.csv').set_index('trajectory').loc[later_ids]
        entry_delay = inputs.insertion_delay_s
        positive = entry_delay > 1e-7
        delay_rows = inputs[['input_time_s', 'actual_input_time_s', 'insertion_delay_s', 'placement']].copy()
        delay_rows['observed_280_s'] = obs.loc[later_ids, '280.0']
        delay_rows['simulated_280_s'] = sim.loc[later_ids, '280.0']
        delay_rows['scenario'] = label
        delays.append(delay_rows.reset_index())
        exit_error = sim.exit_s - obs.exit_s
        left_error = exit_error.loc[north_left]
        checkpoints.append(dict(
            scenario=label, north_entering=len(inputs),
            north_native_insertions=inputs.placement.eq('checked_upstream').sum(),
            north_delayed=positive.sum(), delayed_median_s=entry_delay[positive].median(),
            max_delay_s=entry_delay.max(), north_exit_mae_s=exit_error.abs().mean(),
            north_left_n=len(left_error), north_left_exit_mae_s=left_error.abs().mean(),
            north_left_early_70=left_error.le(-70).sum(), north_left_late_70=left_error.ge(70).sum(),
            simulated_geometric_280=delay_rows.simulated_280_s.notna().sum(),
            median_geometric_280_error_s=(delay_rows.simulated_280_s-delay_rows.observed_280_s).median(),
        ))

    sections = [str(y) for y in SECTIONS[1:]]
    times = pd.concat({'observed': obs, **results}, axis=1).loc[north_left]
    complete = times.loc[:, (slice(None), sections)].dropna()
    endpoints = list(combinations(range(len(complete)), 2))
    deltas = np.array([complete.iloc[j].to_numpy()-complete.iloc[i].to_numpy() for i, j in endpoints])
    usable = deltas[(np.abs(deltas) >= .2).all(axis=1)]
    pair_order = []
    for label, sim in results.items():
        for y in sections:
            ob_index = complete.columns.get_loc(('observed', y))
            si_index = complete.columns.get_loc((label, y))
            reversed_order = (usable[:, ob_index]*usable[:, si_index] < 0).sum()
            pair_order.append(dict(scenario=label, y_m=float(y), comparable_vehicles=len(complete),
                                   comparable_pairs=len(usable), reversed_pairs=reversed_order))
    times.columns = [f'{label}_{name}' for label, name in times.columns]
    times['observed_near_mouth_lane'] = mouth_lanes.reindex(times.index)
    times.to_csv(output / 'north_left_crossing_times.csv', float_format='%.4f')
    lane_rows = []
    for label, sim in results.items():
        error = (sim.exit_s-obs.exit_s).loc[north_left]
        for lane, values in error.groupby(mouth_lanes):
            lane_rows.append(dict(scenario=label, observed_lane=lane, vehicles=len(values),
                                  early_70=values.le(-70).sum(), late_70=values.ge(70).sum(),
                                  median_exit_error_s=values.median()))
    pd.DataFrame(lane_rows).to_csv(output / 'north_left_by_observed_lane.csv', index=False, float_format='%.4f')
    pd.concat(delays).to_csv(output / 'north_entry_delays.csv', index=False, float_format='%.4f')
    order = pd.DataFrame(pair_order)
    order.to_csv(output / 'north_left_pair_order.csv', index=False)
    pd.DataFrame(checkpoints).to_csv(output / 'north_trial_metrics.csv', index=False, float_format='%.4f')
    fig, ax = plt.subplots(figsize=(8.2, 4.3), layout='constrained')
    for label, name in [('baseline_280', '12 版 · 入界 y=280'), ('upstream_310', '仅上移入界'),
                        ('shared_left_edge', '上移入界并允许两条左转道间换道')]:
        rows = order[order.scenario == label]
        if not rows.empty:
            ax.plot(rows.y_m.astype(str), rows.reversed_pairs, marker='o', label=name)
    ax.set(xlabel='沿行驶方向的检查断面 y（米）', ylabel='与实测先后顺序相反的车对',
           title=f'北左转过线顺序 · {len(complete)} 辆车，{len(usable):,} 个可比较车对')
    ax.grid(axis='y', alpha=.24)
    ax.legend(frameon=False)
    fig.savefig(output / '06_north_left_pair_order.png', dpi=150)
    plt.close(fig)
    print(pd.DataFrame(checkpoints).to_string(index=False))
    print(pd.DataFrame(pair_order).to_string(index=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, default=ROOT / 'outputs/experiments/four_approaches_north_queue_revision/sim')
    parser.add_argument('--trial', type=Path, default=ROOT / 'outputs/experiments/four_approaches_north_boundary_310/sim')
    parser.add_argument('--sensitivity', nargs=2, action='append', metavar=('LABEL', 'DIRECTORY'), default=[])
    parser.add_argument('--output', type=Path, default=ROOT / 'outputs/experiments/four_approaches_north_boundary_310/eval')
    args = parser.parse_args()
    compare(args.baseline, args.trial, {label: Path(folder) for label, folder in args.sensitivity}, args.output)
