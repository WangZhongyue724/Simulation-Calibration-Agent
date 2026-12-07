"""Compare arrivals and crossings on J2 approach lanes within each modeled cycle."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from corridor.reconstruction.infer_signal import road_links
from corridor.reconstruction.replay_trials import NETWORK, REVIEW, get_fcd, prepare_reference
from corridor.reconstruction.traffic_replay import read_observations


BASELINE = 'bay_speed_j2_half'
OUTPUT = REVIEW.parent/'ordered_repairs_20261201'
APPROACHES = {'NS': 'N_in', 'NE': 'N_in', 'SN': 'S_in'}


def cycle_starts(program, rules, movement):
    relevant = [rule['index'] for rule in rules if rule['movement'] == movement]
    starts, time, active = [], 0., False
    for phase in program:
        green = any(phase.get('state')[i] in 'Gg' for i in relevant)
        if green and not active:
            starts.append(round(time, 4))
        active = green
        time += float(phase.get('duration'))
    return np.asarray(starts)


def run(trial=BASELINE):
    OUTPUT.mkdir(parents=True,exist_ok=True)
    junctions, via = road_links(NETWORK)
    rules = junctions['J2'][0]
    incoming = {rule['index']:rule['lane'] for rule in rules}
    observed = read_observations()
    detail = []
    for period in (1,2):
        run_path = REVIEW/'trials'/trial/'seed42'/f'period{period}'
        obs, _ = prepare_reference(period, observed)
        sim, _ = get_fcd(run_path/'simulation.fcd.xml.gz',via)
        program = ET.parse(run_path/f'period{period}.add.xml').getroot().find("./tlLogic[@id='J2']")
        ref = pd.read_csv(run_path/'paired_stopline_crossings.csv').query("junction=='J2'").copy()
        ref['observed_lane'] = ref.link_index.map(incoming)
        links = sim.loc[sim.sumo_lane.isin(via)].copy()
        links = links.loc[links.sumo_lane.map(lambda lane:via[lane]['junction']).eq('J2')]
        links['simulated_lane'] = links.sumo_lane.map(lambda lane:via[lane]['lane'])
        ref['tick'] = ref.simulated_s.mul(10).round().astype('Int64')
        ref = ref.merge(links[['vehicle_id','tick','simulated_lane']],
                        on=['vehicle_id','tick'],how='left',validate='one_to_one')
        for movement, edge in APPROACHES.items():
            group = ref.loc[ref.movement.eq(movement)].copy()
            starts = cycle_starts(program,rules,movement)
            for side, frame in [('observed',obs),('simulated',sim)]:
                rows = frame[frame.sumo_edge.eq(edge)].sort_values('tick').drop_duplicates('vehicle_id')
                group[f'{side}_entry_lane'] = group.vehicle_id.map(rows.set_index('vehicle_id').sumo_lane)
                group[f'{side}_entry_s'] = group.vehicle_id.map(rows.set_index('vehicle_id').tick)/10
                for event,time in [('entry',f'{side}_entry_s'),('crossing',f'{side}_s')]:
                    group[f'{side}_{event}_cycle'] = pd.Series(
                        np.searchsorted(starts,group[time],side='right'),index=group.index).where(group[time].notna())
                for event,lane,time in [('entry',f'{side}_entry_lane',f'{side}_entry_s'),
                                        ('crossing',f'{side}_lane',f'{side}_s')]:
                    cycle = f'{side}_{event}_cycle'
                    group[f'{side}_{event}_order'] = group.groupby([lane,cycle])[time].rank(method='first')
            detail.append(group.assign(period=period))
    rows=pd.concat(detail,ignore_index=True)
    rows.to_csv(OUTPUT/f'{trial}_j2_vehicle_cycles.csv',index=False)
    long=[]
    for side in ('observed','simulated'):
        for event,lane,time in [('entry',f'{side}_entry_lane',f'{side}_entry_s'),
                                ('crossing',f'{side}_lane',f'{side}_s')]:
            series=rows.sort_values(time).rename(columns={
                lane:'lane',f'{side}_{event}_cycle':'cycle',time:'seconds'})
            stat=series.groupby(['period','movement','lane','cycle']).seconds.agg(['size','min','max'])
            long.append(stat.reset_index().assign(source=side,event=event))
    pd.concat(long,ignore_index=True).to_csv(OUTPUT/f'{trial}_j2_lane_cycles.csv',index=False)


if __name__=='__main__':
    run()
