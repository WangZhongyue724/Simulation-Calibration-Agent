"""Compare J2 repair trials without mixing their scores with the original search."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

import sys

_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration'))

from j2_evaluator import (ORIGINAL_PROTOCOL, ROOT, crossing, evaluate_samples, gate, protocol, read_simulation,
                          trajectory_groups)
from evaluate import network_signature


def same_except_north_bay(base, trial):
    def signature(node):
        return (node.tag, tuple(sorted(node.attrib.items())), tuple(map(signature,node)))

    def unchanged_parts(path):
        for node in ET.parse(path).getroot():
            ident = node.get('id', '')
            if (node.tag in {'edge','junction'} and
                    (ident in {'N_top','N_left_entry','N_LEFT_ENTRY'} or
                     ident.startswith((':GAR_',':N_LEFT_ENTRY_')))):
                continue
            yield signature(node)

    return list(unchanged_parts(base)) == list(unchanged_parts(trial))


def audit(output, trials):
    rules, current_reference = protocol()
    _, reference = protocol(ORIGINAL_PROTOCOL)
    output.mkdir(parents=True, exist_ok=True)
    cohort = pd.read_csv(reference/'complete_cohort.csv')
    original = json.loads((reference/'manifest.json').read_text('utf-8'))
    obs = pd.read_csv(reference/'post_entry_observed_trajectories.csv').rename(columns={'lane_id':'lane'})
    obs['t'] = (obs.global_time-original['simulation_time_origin_unix_ms'])/1000
    obs['speed'] = obs.v_vel*.3048
    original_signal = pd.read_csv(reference/'actual_signal_states.csv').set_index('time_s').state
    original_network = network_signature(reference/'diagnostic.net.xml')
    fixed_plan = pd.read_csv(reference/'input_states.csv').set_index('trajectory').sort_index()
    plan_fields = ['tick','x','y','speed_m_s','angle_deg','vehicle_class','edge_hint','lane_hint_id']
    initial = set(cohort.loc[cohort.input_source.eq('initial_snapshot'),'trajectory'])
    north_ids = set(cohort.loc[cohort.approach.eq('N') & cohort.exit_side.eq('S'),'trajectory'])
    north_gate = gate(['y',147.4,-1,-25,2])
    obs_group = trajectory_groups(obs[obs.trajectory.isin(north_ids)])
    obs_cross = {ident:crossing(track,north_gate) for ident,track in obs_group.items()}
    north_left_ids = set(cohort.loc[cohort.approach.eq('N') & cohort.exit_side.eq('E'),'trajectory'])
    lane_map = {**rules['queue']['simulated_lane_codes'], 'N_left_entry_3':12, 'N_left_entry_4':11}
    summary, crossings = [], []
    for name, path in [('baseline', reference), *trials]:
        record = {'scenario':name,'directory':str(path)}
        summary.append(record)
        meta = json.loads((path/'manifest.json').read_text('utf-8'))
        check = meta.get('simulation_checks')
        if check is None:
            record['status'] = 'incomplete_run'
            continue
        record.update(seed=check['seed'], completed=check['completed'], collisions=len(check['collision_events']),
                      teleports=len(check['teleport_events']))
        if record['completed'] != len(cohort) or record['collisions'] or record['teleports']:
            record['status'] = 'failed_safety_check'
            continue
        record['status'] = 'scored'
        changed_bay = meta.get('north_lane_trial',{}).get('north_bay_start_y_m') is not None
        if changed_bay and not same_except_north_bay(current_reference/'diagnostic.net.xml',path/'diagnostic.net.xml'):
            raise ValueError(f'Trial changed network outside the north bay: {name}')
        if not changed_bay and network_signature(path/'diagnostic.net.xml') != original_network:
            raise ValueError(f'Trial changed geometry or connectivity: {name}')
        plan = pd.read_csv(path/'input_states.csv').set_index('trajectory').sort_index()
        connector_ids=meta.get('connector_entries',[])
        base_pose_fields=[field for field in plan_fields if field not in {'edge_hint','lane_hint_id'}]
        if (not plan[base_pose_fields].equals(fixed_plan[base_pose_fields])
                or not plan.drop(index=connector_ids)[plan_fields].equals(
                    fixed_plan.drop(index=connector_ids)[plan_fields])):
            raise ValueError(f'Trial changed request poses or clocks: {name}')
        signal = pd.read_csv(path/'actual_signal_states.csv').set_index('time_s').state
        common = original_signal.index.intersection(signal.index)
        differences = [(t, [i for i,(a,b) in enumerate(zip(original_signal[t],signal[t])) if a!=b])
                       for t in common if original_signal[t]!=signal[t]]
        if any(not 95.1<=t<=100.5 or set(links)-set(range(4)) for t,links in differences):
            raise ValueError(f'Signal changed outside the target interval: {name}')
        record['signal_steps_changed'] = len(differences)
        if differences:
            north_end = signal.loc[95.1:101.9].map(lambda state: any(c!='r' for c in state[:4]))
            first_red = north_end.index[~north_end][0]
            next_east = signal.loc[101.9:].map(lambda state: any(c!='r' for c in state[6:9]))
            clearance = next_east.index[next_east][0]-first_red
            if clearance < 1.5-1e-8:
                raise ValueError(f'Applied north-to-east all-red interval too short: {name}')
            record['clearance_s'] = clearance
        sim = read_simulation(path/'simulation.fcd.xml',rules['step_s'],initial)
        east_exit=gate(meta['gates']['N']['exit'])
        east_id='S1-292'
        obs_east=crossing(obs[obs.trajectory.eq(east_id)].sort_values('t'),east_exit)
        sim_east=crossing(sim[sim.trajectory.eq(east_id)].sort_values('t'),east_exit)
        if obs_east is not None and sim_east is not None:
            record.update(east_292_exit_s=sim_east,east_292_error_s=sim_east-obs_east)
        snapshot = sim[sim.t.eq(110.4) & sim.y.between(147.4,250.) & sim.speed.lt(.5)
                       & sim.trajectory.isin(north_left_ids)]
        lane_counts = snapshot.lane.map(lane_map).value_counts()
        record.update(snapshot_lane11=int(lane_counts.get(11,0)),snapshot_lane12=int(lane_counts.get(12,0)))
        detail = output/name
        detail.mkdir(exist_ok=True)
        try:
            metrics, diagnostics = evaluate_samples(obs, sim, cohort, meta, rules, detail)
        except ValueError as exc:
            record.update(status='invalid_measurements', error=str(exc))
            continue
        record.update(metrics)
        record.update(left_exit_mae_s=diagnostics['left_exit_mae_s'], all_exit_mae_s=diagnostics['all_exit_mae_s'],
                      left_ge70=diagnostics['left_early_70']+diagnostics['left_late_70'])
        lane_rows = [pd.read_csv(detail/f'north_left_passages_{mode}.csv').set_index('trajectory').lane
                     for mode in ('observed','simulated')]
        record['north_left_lane_matches'] = int(lane_rows[0].eq(lane_rows[1]).sum())
        for ident in ('S1-157','S1-206'):
            track = sim[sim.trajectory.eq(ident)].set_index('t')
            record[ident+'_early_lateral_m'] = float(abs(track.loc[.4,'x']-track.loc[0.,'x']))
        errors = []
        for ident, track in trajectory_groups(sim[sim.trajectory.isin(north_ids)]).items():
            obs_time = obs_cross[ident]
            sim_time = crossing(track,north_gate)
            if obs_time is not None and sim_time is not None:
                error = sim_time-obs_time
                errors.append(error)
                crossings.append(dict(scenario=name,trajectory=ident,observed_s=obs_time,
                                      simulated_s=sim_time,error_s=error))
        record['north_straight_stop_mae_s'] = float(np.abs(errors).mean())
        record['north_straight_stop_ge50'] = int((np.abs(errors)>=50).sum())
    frame = pd.DataFrame(summary)
    frame.to_csv(output/'repair_metrics.csv',index=False,float_format='%.4f')
    pd.DataFrame(crossings).to_csv(output/'north_straight_crossings.csv',index=False,float_format='%.4f')
    print(frame.drop(columns='directory').round(3).to_string(index=False))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'outputs/archive/j2_repairs/eval')
    parser.add_argument('--baseline-replications', action='store_true')
    parser.add_argument('trials',type=Path,nargs='+')
    args = parser.parse_args()
    trials = [(path.name,path) for path in args.trials]
    if args.baseline_replications:
        retained = pd.read_csv(ROOT/'outputs/experiments/j2_calibration/eval/seed_validation.csv')
        trials.extend((f'baseline_seed{r.seed}',Path(r.run_directory))
                      for r in retained[retained.stage.eq('baseline_check')].itertuples())
    audit(args.output, trials)
