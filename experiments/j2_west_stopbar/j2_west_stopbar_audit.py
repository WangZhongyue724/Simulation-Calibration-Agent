"""Compare observed west queue positions and verify the west stop-bar trial."""
import json

import pandas as pd

import sys
from pathlib import Path

_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration'))

from j2_evaluator import ROOT, extract_exits, read_simulation, trajectory_groups


def audit():
    original=ROOT/'outputs/archive/j2_a5_window/sim'
    revised=ROOT/'outputs/experiments/j2_west_stopbar/sim'
    output=ROOT/'outputs/experiments/j2_west_stopbar/eval'
    output.mkdir(parents=True,exist_ok=True)
    reference=original/'g1_42'
    cohort=pd.read_csv(reference/'complete_cohort.csv').set_index('trajectory',drop=False)
    west_ids=set(cohort.loc[cohort.approach.eq('W'),'trajectory'])
    initial=set(cohort.loc[cohort.input_source.eq('initial_snapshot'),'trajectory'])
    meta=json.loads((reference/'manifest.json').read_text('utf-8'))
    obs=pd.read_csv(reference/'post_entry_observed_trajectories.csv')
    obs['t']=(obs.global_time-meta['simulation_time_origin_unix_ms'])/1000
    obs['speed']=obs.v_vel*.3048
    west=obs[obs.trajectory.isin(west_ids) & obs.x.between(-38,-10) &
             obs.y.between(111,128) & obs.speed.lt(.35)][['trajectory','t','x','y']]
    obs_exit=pd.Series(extract_exits(trajectory_groups(obs),cohort,meta,420))
    rows,snapshots=[],[]
    for seed in (42,43,44):
        base=original/f'g1_{seed}'
        trial=revised/f'w{seed}'
        for filename in ('complete_cohort.csv','complete_cohort.rou.xml','candidate_tls_timeline.csv'):
            if (base/filename).read_bytes()!=(trial/filename).read_bytes():
                raise ValueError(f'Fixed input changed: {filename}')
        before,after=[pd.read_csv(folder/'actual_signal_states.csv').set_index('time_s').state
                      for folder in (base,trial)]
        common=before.index.intersection(after.index)
        if common.empty or not before.loc[common].equals(after.loc[common]):
            raise ValueError('Applied signals changed')
        for label,path in [('v19',base),('west_stopbar',trial)]:
            check=json.loads((path/'manifest.json').read_text('utf-8'))['simulation_checks']
            sim=read_simulation(path/'simulation.fcd.xml',.1,initial)
            stopped=sim[sim.trajectory.isin(west_ids)&sim.speed.lt(.35)&
                        sim.lane.isin(['W_in_0','W_in_1','W_in_2'])]
            matches=west.merge(stopped[['trajectory','t','x','y','lane']],on=['trajectory','t'],
                               suffixes=('_obs','_sim'))
            matches['abs_x_error_m']=(matches.x_sim-matches.x_obs).abs()
            snapshot=matches[matches.t.eq(98.4)].assign(variant=label,seed=seed)
            snapshots.append(snapshot)
            exit_times=pd.Series(extract_exits(trajectory_groups(sim),cohort,meta,420))
            error=(exit_times-obs_exit).abs()
            log=(path/'run.log').read_text(encoding='utf-8',errors='replace')
            rows.append(dict(variant=label,seed=seed,completed=check['completed'],
                             collisions=len(check['collision_events']),teleports=len(check['teleport_events']),
                             west_paired_vehicles=matches.trajectory.nunique(),
                             west_stop_mean_abs_x=matches.groupby('trajectory').abs_x_error_m.mean().mean(),
                             n_98p4=len(snapshot),mae_98p4=snapshot.abs_x_error_m.mean(),
                             west_exit_mae_s=error.loc[sorted(west_ids)].mean(),all_exit_mae_s=error.mean(),
                             west_emergency_braking_logs=sum('emergency braking on lane' in line and "'W_in_" in line
                                                             for line in log.splitlines())))
    result=pd.DataFrame(rows)
    result.to_csv(output/'metrics.csv',index=False,float_format='%.4f')
    pd.concat(snapshots).to_csv(output/'west_snapshot_98p4.csv',index=False,float_format='%.4f')
    print(result.round(3).to_string(index=False))


if __name__=='__main__':
    audit()
