"""Compare matched vehicles in clock-only boundary replay experiments."""

from pathlib import Path
import hashlib
import json

import pandas as pd

from corridor.reconstruction.audit_j2_cycles import OUTPUT
from corridor.reconstruction.replay_trials import REVIEW


def compare(target):
    keys = ['vehicle_id','junction','movement']
    movements, queues, demand = [], [], []
    for period in (1,2):
        roots = [REVIEW/'trials'/f'ordered_{target}_{clock}'/'seed42'/f'period{period}'
                 for clock in ('sim_clock','observed_clock')]
        for file in ('corridor.net.xml',f'period{period}.add.xml'):
            checks = [hashlib.sha256((path/file).read_bytes()).hexdigest() for path in roots]
            if checks[0] != checks[1]:
                raise ValueError(f'Replay conditions changed for {target}: {file}')
        inputs = [pd.read_csv(path/'vehicle_input_audit.csv') for path in roots]
        replayed = [frame[frame.input_pos_strategy.eq('diagnostic_boundary_arrival')].set_index('vehicle_id')
                    for frame in inputs]
        if set(replayed[0].index) != set(replayed[1].index):
            raise ValueError('The boundary arrival cohorts differ')
        columns = ['vehicle_id','departure_edge','departure_lane','depart_pos_m','route']
        if not replayed[0].reset_index()[columns].equals(replayed[1].reset_index()[columns]):
            raise ValueError('The boundary arrival route, lane, or position changed')
        table = replayed[0][['departure_edge','departure_lane','depart_s','actual_depart_s']].join(
            replayed[1][['depart_s','actual_depart_s']],lsuffix='_sim_clock',rsuffix='_observed_clock')
        table.assign(period=period).to_csv(OUTPUT/f'{target}_actual_boundary_period{period}.csv')
        for clock,path,frame in zip(('sim_clock','observed_clock'),roots,replayed):
            safety = json.loads((path/'evaluation.json').read_text())['safety']
            delay=frame.depart_delay_s
            demand.append(dict(period=period,clock=clock,replayed=len(frame),delay_p95_s=delay.quantile(.95),
                               delay_max_s=delay.max(),**safety))
        cross = [pd.read_csv(path/'paired_stopline_crossings.csv')[keys+['cross_error_s']] for path in roots]
        common = cross[0].merge(cross[1],on=keys,validate='one_to_one',suffixes=('_sim_clock','_observed_clock'))
        common = common.loc[common.junction.eq(target.upper())]
        for cohort, frame in [('all',common),('replayed',common[common.vehicle_id.isin(replayed[0].index)])]:
            for movement,group in frame.groupby('movement'):
                paired=group.dropna()
                row=dict(period=period,cohort=cohort,movement=movement,observed=len(group),paired=len(paired))
                for clock in ('sim_clock','observed_clock'):
                    values=paired[f'cross_error_s_{clock}'].abs()
                    row[f'mae_{clock}_s']=values.mean()
                    row[f'large_{clock}']=values.ge(60).sum()
                    row[f'covered_{clock}']=group[f'cross_error_s_{clock}'].count()
                movements.append(row)
        queue=[pd.read_csv(path/'queues.csv') for path in roots]
        pairs=queue[0].merge(queue[1],on=['junction','approach_edge'],validate='one_to_one',
                             suffixes=('_sim_clock','_observed_clock'))
        queues.append(pairs[pairs.junction.eq(target.upper())].assign(period=period))
    pd.DataFrame(movements).to_csv(OUTPUT/f'{target}_replay_movements.csv',index=False)
    pd.DataFrame(demand).to_csv(OUTPUT/f'{target}_replay_safety.csv',index=False)
    pd.concat(queues,ignore_index=True).to_csv(OUTPUT/f'{target}_replay_queues.csv',index=False)


if __name__=='__main__':
    import sys
    compare(sys.argv[1])
