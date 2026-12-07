"""Extract observed and simulated traffic indicators for the three v21 runs."""
import json

import numpy as np
import pandas as pd

import sys
from pathlib import Path

_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration'))
sys.path.insert(0, str(_REPO / 'experiments/j2_a5_rules'))

from j2_a5_rules_audit import LEFT_LANES
from j2_evaluator import (ROOT, PROTOCOL, evaluate_samples, extract_exits, read_simulation,
                          trajectory_groups, validate_run)
from evaluate import interval_stats
from j2_garage_queue_audit import garage_rows

OUT = ROOT / 'outputs/experiments/j2_west_garage/eval/traffic_comparison'
RUNS = ROOT / 'outputs/experiments/j2_west_garage/sim'


def motion_pair(obs, sim, obs_end, sim_end):
    start = max(obs.t.iloc[0], sim.t.iloc[0])
    rows = []
    for track, end in ((obs, obs_end), (sim, sim_end)):
        times = track.t.to_numpy()
        if end <= start or np.any(np.diff(times)[(times[:-1] < end) &
                                                  (times[1:] > start)] > .100001):
            return {}
        rows.append(interval_stats(times, track.speed, start, end))
    motion = {f'{label}_{key}': value for label, row in zip(('obs', 'sim'), rows)
              for key, value in row.items()}
    common_times = np.arange(np.ceil(start), min(obs_end, sim_end), 1)
    if common_times.size:
        dx, dy = (np.interp(common_times, sim.t, sim[key]) -
                  np.interp(common_times, obs.t, obs[key]) for key in ('x', 'y'))
        motion.update(position_error_m=np.hypot(dx, dy).mean(), position_n=len(common_times))
    return motion


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rules = json.loads(PROTOCOL.read_text('utf-8'))
    reference = RUNS / 'l12_42'
    cohort = pd.read_csv(reference / 'complete_cohort.csv')
    initial = set(cohort.loc[cohort.input_source.eq('initial_snapshot'), 'trajectory'])
    left = set(cohort.loc[cohort.approach.eq('N') & cohort.exit_side.eq('E'), 'trajectory'])
    observed = pd.read_csv(reference / 'post_entry_observed_trajectories.csv').rename(columns={'lane_id': 'lane'})
    meta = json.loads((reference / 'manifest.json').read_text('utf-8'))
    observed['t'] = (observed.global_time - meta['simulation_time_origin_unix_ms']) / 1000
    observed['speed'] = observed.v_vel * .3048
    og = trajectory_groups(observed)
    obs_exits = extract_exits(og, cohort, meta, rules['exit_horizon_s'])
    rows, scores = [], {}
    for seed in rules['seeds']:
        run = RUNS / f'l12_{seed}'
        target = OUT / f'seed{seed}'
        target.mkdir(exist_ok=True)
        meta = json.loads((run / 'manifest.json').read_text('utf-8'))
        if meta['simulation_checks']['seed'] != seed or meta['garage_observed_queue_lanes'] != [12]:
            raise ValueError(f'Unexpected simulation variant at {run}')
        validate_run(run, reference, meta, cohort)
        for name in ('complete_cohort.csv', 'post_entry_observed_trajectories.csv'):
            if (run / name).read_bytes() != (reference / name).read_bytes():
                raise ValueError(f'Observed input differs at {run / name}')
        sim = read_simulation(run / 'simulation.fcd.xml', rules['step_s'], initial)
        sg = trajectory_groups(sim)
        sim_exits = extract_exits(sg, cohort, meta, rules['exit_horizon_s'])
        metrics, diagnostics = evaluate_samples(observed, sim, cohort, meta, rules, target)
        scores[seed] = {**metrics, **diagnostics}
        requested = pd.read_csv(run / 'input_state_audit.csv').set_index('trajectory').input_time_s
        for car in cohort.itertuples(index=False):
            ident = car.trajectory
            row = dict(seed=seed, trajectory=ident, approach=car.approach, exit_side=car.exit_side,
                       obs_exit_s=obs_exits[ident], sim_exit_s=sim_exits[ident],
                       obs_request_to_exit_s=obs_exits[ident]-requested[ident],
                       sim_request_to_exit_s=sim_exits[ident]-requested[ident])
            row.update(motion_pair(og[ident], sg[ident], obs_exits[ident], sim_exits[ident]))
            rows.append(row)
        times = pd.Index(range(80, 141), name='time_s')
        mapped = sim.assign(lane=sim.lane.map(LEFT_LANES))
        local = {name: garage_rows(frame, left).groupby('t').size().reindex(times, fill_value=0)
                 for name, frame in [('observed', observed), ('simulated', mapped)]}
        pd.DataFrame(local).to_csv(target / 'garage.csv', index_label='time_s')
        print(f'Trajectories compared for seed {seed}', flush=True)
    pd.DataFrame(rows).to_csv(OUT / 'per_vehicle.csv', index=False, float_format='%.6f')
    (OUT / 'protocol_metrics.json').write_text(json.dumps(scores, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
