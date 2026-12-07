"""Separate inbound timing errors from local discharge and visibility errors."""

import argparse
from pathlib import Path

import numpy as np
import pandas as pd

from corridor.reconstruction.infer_signal import road_links
from corridor.reconstruction.compare_replay_trials import signal_counts
from corridor.reconstruction.replay_trials import NETWORK, REVIEW, get_fcd, prepare_reference
from corridor.reconstruction.traffic_replay import WINDOW_SECONDS, read_observations


CASES = {
    'J2_NS': ('J2', 'NS', 'J3', ('N_left_entry', 'N_mid', 'N_in')),
    'J2_NE': ('J2', 'NE', 'J3', ('N_left_entry', 'N_mid', 'N_in')),
    'J2_SN': ('J2', 'SN', 'J1', ('S_up', 'S_in')),
    'J4_SN': ('J4', 'SN', 'J3', ('C34_NB_M', 'J4_S_in')),
}


def first_on_edge(frame, edge):
    ordered = frame.sort_values(['vehicle_id','tick'])
    prior = ordered.groupby('vehicle_id')[['tick','sumo_edge']].shift()
    first = ordered.loc[ordered.sumo_edge.eq(edge)].drop_duplicates('vehicle_id')
    continuous = first.tick.sub(prior.tick.reindex(first.index)).between(1,4)
    prior_edge = prior.sumo_edge.reindex(first.index)
    first = first[continuous & prior_edge.notna() & prior_edge.ne(edge)].set_index('vehicle_id')
    return first.tick / 10


def run(trial, output):
    output.mkdir(parents=True, exist_ok=True)
    _, via = road_links(NETWORK)
    data = read_observations()
    tracks, queues, signals = [], [], []
    for period in (1, 2):
        path = REVIEW/'trials'/trial/'seed42'/f'period{period}'
        obs, _ = prepare_reference(period, data)
        sim, _ = get_fcd(path/'simulation.fcd.xml.gz', via)
        cross = pd.read_csv(path/'paired_stopline_crossings.csv')
        for proof, cohort in [('all_recorded',cross),('observed_exit',cross[cross.exit_verified])]:
            counts=signal_counts(path,period,cohort).rename('count').reset_index()
            signals.append(counts.assign(period=period,cohort=proof))
        for case, (junction, move, upstream, edges) in CASES.items():
            group = cross[cross.junction.eq(junction)&cross.movement.eq(move)].set_index('vehicle_id')
            detail = group[['observed_s','simulated_s','cross_error_s','tail_to_green_end_s','exit_verified']].copy()
            preceding = cross[cross.junction.eq(upstream)].dropna(subset=['cross_error_s'])
            preceding = preceding.drop_duplicates('vehicle_id',keep=False).set_index('vehicle_id')
            detail['upstream_error_s'] = preceding.cross_error_s
            for edge in edges:
                detail[f'{edge}_observed_s'] = first_on_edge(obs, edge)
                detail[f'{edge}_simulated_s'] = first_on_edge(sim, edge)
                detail[f'{edge}_error_s'] = detail[f'{edge}_simulated_s'].sub(detail[f'{edge}_observed_s'])
            detail['local_error_growth_s'] = detail.cross_error_s.sub(detail[f'{edges[-1]}_error_s'])
            tracks.append(detail.reset_index().assign(period=period,case=case))
        ticks = np.arange(0,WINDOW_SECONDS[period-1]*10,2)
        keys=['vehicle_id','tick']
        common = obs[keys].merge(sim[keys],on=keys,validate='one_to_one')
        sim_common = sim.merge(common,on=keys,validate='one_to_one')
        obs_common = obs.merge(common,on=keys,validate='one_to_one')
        for edge in ('N_in','S_in','J4_S_in'):
            rows = pd.DataFrame({'tick':ticks}).set_index('tick')
            for label, frame in [('observed',obs),('sim_all',sim),
                                 ('obs_same_vehicle_frame',obs_common),('sim_same_vehicle_frame',sim_common)]:
                rows[label] = frame[frame.sumo_edge.eq(edge)&frame.speed.lt(.5)].groupby('tick').size()
            queues.append(rows.fillna(0).reset_index().assign(period=period,edge=edge))
    events=pd.concat(tracks,ignore_index=True)
    events.to_csv(output/'checkpoint_errors.csv',index=False)
    series=pd.concat(queues,ignore_index=True)
    series.to_csv(output/'queue_synchronized.csv',index=False)
    columns=['observed','sim_all','obs_same_vehicle_frame','sim_same_vehicle_frame']
    series.groupby(['period','edge'])[columns].quantile(.95).to_csv(output/'queue_p95.csv')
    pd.concat(signals,ignore_index=True).to_csv(output/'signal_evidence.csv',index=False)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial')
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    run(args.trial,args.output)
