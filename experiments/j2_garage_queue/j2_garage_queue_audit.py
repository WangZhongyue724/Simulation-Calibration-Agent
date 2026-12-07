"""Compare continuous GAR queues while preserving the v20 western stop bar."""
import json
import xml.etree.ElementTree as ET

import pandas as pd

import sys
from pathlib import Path

_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration'))
sys.path.insert(0, str(_REPO / 'experiments/j2_a5_rules'))

from j2_a5_rules_audit import LEFT_LANES
from j2_evaluator import ROOT, extract_exits, read_simulation, trajectory_groups


def network_key(node):
    return node.tag, tuple(sorted(node.attrib.items())), tuple(map(network_key,node))


def verify_geometry(path, expected, lanes):
    network=ET.parse(path).getroot()
    changed=[]
    for link in network.findall("./connection[@from='N_left_entry'][@to='N_mid']"):
        raw=15-int(link.get('fromLane'))
        if raw in lanes:
            if link.attrib.pop('keepClear',None)!='false':
                raise ValueError('Missing garage queue permission')
            changed.append(raw)
    if set(changed)!=set(lanes) or network_key(network)!=expected:
        raise ValueError('Unexpected changes outside verified GAR links')


def garage_rows(data, ids):
    return data[data.trajectory.isin(ids) & data.y.between(217,230) &
                data.speed.lt(.5) & data.lane.isin([11,12])]


def lane12_max_head_spacing(data, ids):
    line=data.loc[data.trajectory.isin(ids) & data.t.eq(108.8) & data.lane.eq(12) &
                  data.y.between(202,241) & data.speed.lt(.5),'y'].sort_values()
    if len(line)<2:
        raise ValueError('Insufficient stopped vehicles to measure head spacing')
    return line.diff().max()


def audit():
    baseline=ROOT/'outputs/experiments/j2_west_stopbar/sim'
    trials=ROOT/'outputs/experiments/j2_west_garage/sim'
    output=ROOT/'outputs/experiments/j2_west_garage/eval'
    output.mkdir(parents=True,exist_ok=True)
    first=baseline/'w42'
    meta=json.loads((first/'manifest.json').read_text('utf-8'))
    cohort=pd.read_csv(first/'complete_cohort.csv')
    left=set(cohort.loc[cohort.approach.eq('N')&cohort.exit_side.eq('E'),'trajectory'])
    west=set(cohort.loc[cohort.approach.eq('W'),'trajectory'])
    west_to_north=set(cohort.loc[cohort.approach.eq('W')&cohort.exit_side.eq('N'),'trajectory'])
    initials=set(cohort.loc[cohort.input_source.eq('initial_snapshot'),'trajectory'])
    obs=pd.read_csv(first/'post_entry_observed_trajectories.csv').rename(columns={'lane_id':'lane'})
    obs['t']=(obs.global_time-meta['simulation_time_origin_unix_ms'])/1000
    obs['speed']=obs.v_vel*.3048
    obs_exits=pd.Series(extract_exits(trajectory_groups(obs),cohort,meta,420))
    times=pd.Index(range(80,141),name='t')
    observed=garage_rows(obs,left)
    obs_curve=observed.groupby('t').size().reindex(times,fill_value=0)
    rows=[]
    for seed in (42,43,44):
        reference=baseline/f'w{seed}'
        expected=network_key(ET.parse(reference/'diagnostic.net.xml').getroot())
        signal=pd.read_csv(reference/'actual_signal_states.csv').set_index('time_s').state
        for variant,path,lanes in [('v20',reference,()),('l12',trials/f'l12_{seed}',(12,)),
                                   ('both',trials/f'both_{seed}',(11,12))]:
            verify_geometry(path/'diagnostic.net.xml',expected,lanes)
            for name in ('complete_cohort.csv','complete_cohort.rou.xml','candidate_tls_timeline.csv'):
                if (reference/name).read_bytes()!=(path/name).read_bytes():
                    raise ValueError(f'Fixed input changed: {name}')
            result=json.loads((path/'manifest.json').read_text('utf-8'))['simulation_checks']
            states=pd.read_csv(path/'actual_signal_states.csv').set_index('time_s').state
            common=signal.index.intersection(states.index)
            if common.empty or not signal.loc[common].equals(states.loc[common]):
                raise ValueError('Applied signal changed')
            row=dict(variant=variant,seed=seed,completed=result['completed'],
                     collisions=len(result['collision_events']),teleports=len(result['teleport_events']))
            rows.append(row)
            if row['completed']!=len(cohort) or row['collisions'] or row['teleports']:
                continue
            sim=read_simulation(path/'simulation.fcd.xml',.1,initials)
            mapped=sim.assign(lane=sim.lane.map(LEFT_LANES))
            local=garage_rows(mapped,left)
            curve=local.groupby('t').size().reindex(times,fill_value=0)
            row.update(garage_presence_mae=(curve-obs_curve).abs().mean(),
                       garage_at_108p8=local.t.eq(108.8).sum(),
                       garage_at_129p2=local.t.eq(129.2).sum(),
                       lane12_head_spacing_m=lane12_max_head_spacing(mapped,left),
                       observed_lane12_head_spacing_m=lane12_max_head_spacing(obs,left))
            sim_exits=pd.Series(extract_exits(trajectory_groups(sim),cohort,meta,420))
            err=(sim_exits-obs_exits).abs()
            row.update(all_exit_mae=err.mean(),left_exit_mae=err.loc[sorted(left)].mean(),
                       left_ge70=err.loc[sorted(left)].ge(70).sum(),
                       west_exit_mae=err.loc[sorted(west)].mean(),
                       west_to_north_mae=err.loc[sorted(west_to_north)].mean(),
                       s1332_signed_exit=sim_exits['S1-332']-obs_exits['S1-332'])
            print(row,flush=True)
    print('Observed GAR stopped counts',observed.t.eq(108.8).sum(),observed.t.eq(129.2).sum())
    pd.DataFrame(rows).to_csv(output/'metrics.csv',index=False,float_format='%.4f')


if __name__=='__main__':
    audit()
