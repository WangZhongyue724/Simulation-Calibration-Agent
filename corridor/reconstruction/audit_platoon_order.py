"""Trace common vehicles from upstream release to downstream stop-line crossing."""

import argparse
from pathlib import Path

import numpy as np
import pandas as pd

from corridor.reconstruction.audit_j2_cycles import BASELINE
from corridor.reconstruction.audit_precalibration import first_on_edge
from corridor.reconstruction.infer_signal import road_links
from corridor.reconstruction.replay_trials import NETWORK, REVIEW, get_fcd, prepare_reference
from corridor.reconstruction.traffic_replay import read_observations


CASES = {
    ('J2', 'NE'): ('J3', 'N_top', 'C23_SB_TAPER', 'N_left_entry', 'N_mid', 'N_in'),
    ('J2', 'NS'): ('J3', 'N_top', 'C23_SB_TAPER', 'N_left_entry', 'N_mid', 'N_in'),
    ('J2', 'SN'): ('J1', 'C12_NB', 'S_up', 'S_in'),
    ('J4', 'SN'): ('J3', 'C34_NB_S', 'C34_NB_M', 'J4_S_in'),
}


def order_checkpoints(events, checkpoints, tolerance_s=.5):
    """Count comparable pair reversals and their first occurrence along the path."""
    comparable = np.zeros((len(events), len(events)), dtype=bool)
    seen = comparable.copy()
    results = []
    for name in checkpoints:
        observed = events[f'{name}_obs'].to_numpy()
        simulated = events[f'{name}_sim'].to_numpy()
        delta_obs = observed[:, None] - observed
        delta_sim = simulated[:, None] - simulated
        eligible = np.triu((abs(delta_obs) > tolerance_s) & (abs(delta_sim) > tolerance_s), k=1)
        reversed_order = eligible & (np.sign(delta_obs) != np.sign(delta_sim))
        skew = simulated - observed
        results.append(dict(checkpoint=name, vehicles=len(events), comparable_pairs=int(eligible.sum()),
                            inversions=int(reversed_order.sum()),
                            first_inversions=int((reversed_order & ~seen).sum()),
                            newly_inverted_with_prior=int((reversed_order & comparable & ~seen).sum()),
                            mae_s=float(abs(skew).mean()), errors_60=int((abs(skew) >= 60).sum())))
        comparable |= eligible
        seen |= reversed_order
    return results


def boundary_events(frame, edge):
    crossing = first_on_edge(frame, edge).rename('time').reset_index()
    crossing['tick'] = crossing.time.mul(10).round().astype(int)
    return crossing.merge(frame[['vehicle_id', 'tick', 'sumo_lane']],
                          on=['vehicle_id', 'tick'], validate='one_to_one').set_index('vehicle_id')


def run(output, trial=BASELINE):
    output.mkdir(parents=True, exist_ok=False)
    _, via = road_links(NETWORK)
    observations = read_observations()
    comparison = []
    for period in (1, 2):
        folder = REVIEW / 'trials' / trial / 'seed42' / f'period{period}'
        obs, _ = prepare_reference(period, observations)
        sim, _ = get_fcd(folder / 'simulation.fcd.xml.gz', via)
        crossings = pd.read_csv(folder / 'paired_stopline_crossings.csv').dropna(subset=['simulated_s'])
        edges = {edge for _, *route in CASES.values() for edge in route}
        boundary = {}
        for edge in edges:
            left, right = (boundary_events(frame, edge) for frame in (obs, sim))
            boundary[edge] = pd.concat([left.time.rename('obs'), right.time.rename('sim'),
                                        left.sumo_lane.rename('lane_obs'),
                                        right.sumo_lane.rename('lane_sim')], axis=1)
        for (junction, movement), (upstream, *route) in CASES.items():
            columns = {'observed_s': 'obs', 'simulated_s': 'sim'}
            before = crossings[crossings.junction.eq(upstream)].drop_duplicates('vehicle_id', keep=False)
            after = crossings[crossings.junction.eq(junction) & crossings.movement.eq(movement)]
            events = after.set_index('vehicle_id')[list(columns)].rename(columns=columns).add_prefix('stop_')
            events = events.join(before.set_index('vehicle_id')[list(columns)].rename(
                columns=columns).add_prefix(f'{upstream}_stop_'))
            for edge in route:
                events = events.join(boundary[edge].add_prefix(f'{edge}_'))
            tag = f'{junction}_{movement}'
            events.to_csv(output / f'{tag}_period{period}.csv')
            for cohort, stops in [('full_path', [f'{upstream}_stop', *route, 'stop']),
                                  ('approach_path', [*route, 'stop'])]:
                fixed = events.dropna(subset=[f'{name}_{side}' for name in stops for side in ('obs', 'sim')])
                if fixed.empty:
                    continue
                comparison.extend(dict(period=period, movement=tag, cohort=cohort, **row)
                                  for row in order_checkpoints(fixed, stops))
    pd.DataFrame(comparison).to_csv(output / 'checkpoint_summary.csv', index=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--trial', default=BASELINE)
    args = parser.parse_args()
    run(args.output, args.trial)
