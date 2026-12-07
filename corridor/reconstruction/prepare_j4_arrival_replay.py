"""Prepare paired boundary-replay controls for selected approaches."""

import argparse
import json
from pathlib import Path

import pandas as pd

from corridor.reconstruction.audit_j2_cycles import BASELINE, OUTPUT
from corridor.reconstruction.audit_precalibration import first_on_edge
from corridor.reconstruction.infer_signal import road_links
from corridor.reconstruction.replay_trials import NETWORK, REVIEW, get_fcd, prepare_reference
from corridor.reconstruction.traffic_replay import read_observations


BOUNDARIES = {'j2': (('N_mid','N_in'), ('S_up','S_in')),
              'j4': (('C34_NB_M','J4_S_in'),)}


def run(target='j4'):
    OUTPUT.mkdir(parents=True,exist_ok=True)
    _, via = road_links(NETWORK)
    observations = read_observations()
    base = json.loads(Path('corridor/reconstruction/replay_trials.json').read_text())[BASELINE]
    paths = {name:{} for name in ('sim_clock','observed_clock')}
    for p in (1,2):
        folder = REVIEW/'trials'/BASELINE/'seed42'/f'period{p}'
        sim, _ = get_fcd(folder/'simulation.fcd.xml.gz',via)
        obs, _ = prepare_reference(p,observations)
        ledger = pd.read_csv(folder/'vehicle_input_audit.csv').set_index('vehicle_id')
        selected = []
        for edge,downstream in BOUNDARIES[target]:
            sim_time, obs_time = first_on_edge(sim,edge),first_on_edge(obs,edge)
            valid_routes = ledger.index[ledger.route.str.contains(rf'\b{edge} {downstream}\b',regex=True)]
            common = sim_time.index.intersection(obs_time.index).intersection(valid_routes)
            stop = sim[sim.sumo_edge.eq(edge)].sort_values('tick').drop_duplicates('vehicle_id').set_index('vehicle_id')
            table = stop.loc[common,['sumo_lane','speed']].rename(columns={'sumo_lane':'lane','speed':'speed_mps'})
            selected.append(table.assign(edge=edge,simulated_s=sim_time,observed_s=obs_time).reset_index())
        table = pd.concat(selected,ignore_index=True)
        if not table.vehicle_id.is_unique:
            raise ValueError('A vehicle is present at more than one diagnostic boundary')
        table.to_csv(OUTPUT/f'{target}_boundary_pair_period{p}.csv',index=False)
        for name,col in [('sim_clock','simulated_s'),('observed_clock','observed_s')]:
            path = OUTPUT/f'{target}_{name}_period{p}.csv'
            table.assign(entry_s=table[col]).to_csv(path,index=False)
            paths[name][str(p)] = str(path.resolve())
    configurations = {f'ordered_{target}_{name}':dict(base,arrival_replay_by_period=files)
                     for name,files in paths.items()}
    (OUTPUT/f'{target}_replay_trials.json').write_text(json.dumps(configurations,indent=2),encoding='utf-8')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target',choices=BOUNDARIES,default='j4')
    run(parser.parse_args().target)
