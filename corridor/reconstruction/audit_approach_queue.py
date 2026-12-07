"""Attribute excess simulated stop counts using same-vehicle, same-time observations."""

import argparse
from pathlib import Path

import pandas as pd

from corridor.reconstruction.infer_signal import road_links
from corridor.reconstruction.replay_trials import NETWORK, REVIEW, get_fcd, prepare_reference
from corridor.reconstruction.traffic_replay import WINDOW_SECONDS, read_observations


def classify(obs, sim, edge, ticks, stopped_mps=.5):
    obs_lifetime = obs.groupby('vehicle_id').tick.agg(first='min', last='max')
    keys = ['vehicle_id', 'tick']
    sim_queue = sim.loc[sim.sumo_edge.eq(edge) & sim.speed.lt(stopped_mps), keys]
    marked = sim_queue.join(obs_lifetime, on='vehicle_id').merge(
        obs[keys + ['sumo_edge', 'speed']], on=keys, how='left', validate='one_to_one')
    categories = {
        'no_observed_track': marked['first'].isna(),
        'before_first': marked.tick.lt(marked['first']),
        'after_last': marked.tick.gt(marked['last']),
        'missing_observation_frame': marked.sumo_edge.isna(),
        'different_edge': marked.sumo_edge.ne(edge),
        'observed_moving': marked.speed.ge(stopped_mps),
    }
    marked['category'] = 'both_stopped'
    for label, mask in reversed(list(categories.items())):
        marked.loc[mask, 'category'] = label
    index = pd.Index(ticks, name='tick')
    series = pd.crosstab(marked.tick, marked.category).reindex(
        index=index, columns=[*categories, 'both_stopped'], fill_value=0)
    series['simulated'] = series.sum(axis=1)
    observed = obs.loc[obs.sumo_edge.eq(edge) & obs.speed.lt(stopped_mps)]
    series['observed'] = observed.groupby('tick').size().reindex(index, fill_value=0)
    return series


def audit(output, names, edge):
    _, via = road_links(NETWORK)
    observations = read_observations()
    frames = []
    summaries = []
    for period in (1, 2):
        obs, _ = prepare_reference(period, observations)
        ticks = range(0, WINDOW_SECONDS[period - 1] * 10, 2)
        for trial in names:
            path = REVIEW / 'trials' / trial / 'seed42' / f'period{period}'
            sim, _ = get_fcd(path / 'simulation.fcd.xml.gz', via)
            queue = classify(obs, sim, edge, ticks)
            high = queue.loc[queue.simulated.ge(queue.simulated.quantile(.95))]
            summary = high.mean().add_prefix('sim_high_queue_mean_')
            p95 = queue[['observed', 'simulated']].quantile(.95).add_suffix('_p95')
            summaries.append(pd.concat([p95, summary]).to_dict() | {'trial': trial, 'period': period})
            frames.append(queue.reset_index().assign(trial=trial, period=period))
    pd.concat(frames, ignore_index=True).to_csv(output/'queue_attribution_timeseries.csv', index=False)
    pd.DataFrame(summaries).to_csv(output/'queue_attribution_summary.csv', index=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('edge')
    parser.add_argument('trials', nargs='+')
    args = parser.parse_args()
    audit(args.output, args.trials, args.edge)
