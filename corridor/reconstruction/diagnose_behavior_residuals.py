"""Audit phase constraints and approach-lane assignment in the accepted replay."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from corridor.reconstruction.infer_signal import road_links
from corridor.reconstruction.replay_trials import NETWORK, REVIEW, get_fcd


OUTPUT = Path('corridor/review/precalibration_20261201')
TRIAL = 'bay_speed_j2_half'


def audit():
    junctions, via = road_links(NETWORK)
    rows = []
    for period in (1, 2):
        run = REVIEW/'trials'/TRIAL/'seed42'/f'period{period}'
        phases = ET.parse(run/f'period{period}.add.xml').getroot()
        lamps = {p.get('id'): np.asarray([list(ph.get('state')) for ph in p
                 for _ in range(round(float(ph.get('duration'))*10))]) for p in phases}
        sim, _ = get_fcd(run/'simulation.fcd.xml.gz',via)
        sim = sim[sim.sumo_lane.isin(via)].copy()
        sim['simulated_link'] = sim.sumo_lane.map(lambda lane: via[lane]['index'])
        sim['junction'] = sim.sumo_lane.map(lambda lane: via[lane]['junction'])
        cross = pd.read_csv(run/'paired_stopline_crossings.csv').dropna(subset=['simulated_s'])
        cross['tick'] = cross.simulated_s.mul(10).round().astype(int)
        cross = cross.merge(sim[['vehicle_id','junction','tick','simulated_link']],
                            on=['vehicle_id','junction','tick'],validate='one_to_one')
        for event in cross.itertuples(index=False):
            links = {d['index']:d for d in junctions[event.junction][0]}
            if not {'lane','movement'} <= links[event.link_index].keys():
                raise ValueError('Missing direction or inbound lane')
            state = lamps[event.junction]
            tick = round(event.observed_s*10)
            near = state[max(0,tick-3):tick+4,event.link_index]
            move_links = [index for index,link in links.items() if link['movement'] == event.movement]
            move_near = state[max(0,tick-3):tick+4][:,move_links]
            rows.append({'period':period,'vehicle_id':event.vehicle_id,'junction':event.junction,
                         'movement':event.movement,'right_turn':event.right_turn,
                         'exit_verified':event.exit_verified,'observed_s':event.observed_s,
                         'simulated_s':event.simulated_s,'error_s':event.cross_error_s,
                         'observed_lane':links[event.link_index]['lane'],
                         'simulated_lane':links[event.simulated_link]['lane'],
                         'obs_time_link_all_red':bool(np.all(near == 'r')),
                         'obs_time_movement_all_red':bool(np.all(move_near == 'r'))})
    df = pd.DataFrame(rows)
    df.to_csv(OUTPUT/'behavior_phase_lane_evidence.csv',index=False)


if __name__ == '__main__':
    audit()
