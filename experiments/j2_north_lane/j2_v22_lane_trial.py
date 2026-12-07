"""Audit measured lane transitions and test a no-swap rule on N_in only."""
import argparse
import json
from pathlib import Path
import shutil
from statistics import median
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from src.calibration.evaluation import extractors as ex
from src.calibration.evaluation.evaluator import PROTOCOL,evaluate_run,load_protocol
from src.calibration.j2_evaluator import SCENE_FILES,dump,sha

BASE = ROOT/'outputs/experiments/j2_west_garage/sim'
PERMISSIONS = {'N_in_4':'changeLeft','N_in_5':'changeRight'}
LANES = {
    'N_left_entry_3':12,'N_left_entry_4':11,':GAR_4_0':12,':GAR_4_1':11,
    'N_mid_3':12,'N_mid_4':11,':N_BAY_0_3':12,':N_BAY_0_4':11,
    'N_in_4':12,'N_in_5':11,':J2_4_0':12,':J2_4_1':11,
}
FIXED = (*SCENE_FILES,'complete_cohort.rou.xml','post_entry_observed_trajectories.csv',
         'restored_arrival_lanes.json')


def observations(run,rules):
    return ex.read_observed(run/'post_entry_observed_trajectories.csv',
                            rules['observation']['origin_unix_ms'])


def left_ids(cohort):
    return set(cohort.loc[cohort.approach.eq('N')&cohort.exit_side.eq('E'),'trajectory'])


def lane_transition_audit(run,cohort,rules):
    lanes = ex.network(run/'diagnostic.net.xml')[0]
    # Along-road slope is removed using the modeled 12-lane centerline.
    center = dict(sorted((y,x) for lane,code in LANES.items() if code==12 and not lane.startswith(':J2')
                         for x,y in lanes[lane][1]))
    obs = observations(run,rules)
    transitions,points = [],[]
    for car,g in obs[obs.trajectory.isin(left_ids(cohort))].groupby('trajectory'):
        g = g.sort_values('t').reset_index(drop=True)
        g['x_relative_m'] = g.x-np.interp(g.y,list(center),list(center.values()))
        labels = g.lane.to_numpy()
        ticks = np.rint(g.t.to_numpy()/rules['step_s']).astype(int)
        for i in range(5,len(g)-5):
            direction = (labels[i-1],labels[i])
            if direction not in ((12,11),(11,12)) or not 147.4<g.y[i]<275:
                continue
            if (len(set(labels[i-5:i]))!=1 or len(set(labels[i:i+5]))!=1 or
                    not (np.diff(ticks[i-5:i+5])==1).all()):
                continue
            before = g.iloc[max(0,i-15):i-5]
            after = g.iloc[i+5:i+15]
            change = median(after.x_relative_m)-median(before.x_relative_m)
            instant = g.x[i]-g.x[i-1]
            expected_sign = 1 if direction==(12,11) else -1
            category = ('continuous_lateral_motion' if change*expected_sign>=.7 and abs(instant)<.5
                        else 'unresolved')
            transitions.append(dict(trajectory=car,t_s=g.t[i],y_m=g.y[i],from_lane=direction[0],
                                    to_lane=direction[1],lateral_change_m=change,last_step_dx_m=instant,
                                    classification=category))
            for row in g.iloc[max(0,i-15):i+15].itertuples():
                points.append(dict(trajectory=car,event_t_s=g.t[i],sample_t_s=row.t,lane=row.lane,
                                   x_m=row.x,y_m=row.y,x_relative_m=row.x_relative_m))
    return pd.DataFrame(transitions),pd.DataFrame(points)


def structural_key(element):
    return element.tag,tuple(sorted(element.attrib.items())),tuple(map(structural_key,element))


def patch_only_permissions(reference,destination,permissions=PERMISSIONS):
    tree = ET.parse(reference)
    for lane,attribute in permissions.items():
        node = tree.find(f".//lane[@id='{lane}']")
        if node is None or attribute in node.attrib or 'authority' in node.get('allow','').split():
            raise ValueError(f'Unexpected permission or vehicle class at {lane}')
        node.set(attribute,'authority')
    tree.write(destination,encoding='utf-8',xml_declaration=True)
    verify_permission_diff(reference,destination,permissions)


def verify_permission_diff(reference,destination,permissions):
    original = ET.parse(reference)
    reloaded = ET.parse(destination)
    for lane,attribute in permissions.items():
        if reloaded.find(f".//lane[@id='{lane}']").attrib.pop(attribute)!='authority':
            raise ValueError(f'Permission patch failed at {lane}')
    if structural_key(original.getroot())!=structural_key(reloaded.getroot()):
        raise ValueError('Something besides the approved permissions changed')


def preflight(output,rules):
    run = BASE/'l12_42'
    output.mkdir(parents=True,exist_ok=False)
    cohort = pd.read_csv(run/'complete_cohort.csv')
    transitions,points = lane_transition_audit(run,cohort,rules)
    transitions.to_csv(output/'observed_lane_transitions.csv',index=False)
    points.to_csv(output/'observed_transition_samples.csv',index=False)
    checks = route_checks(run,cohort,PERMISSIONS)
    checks.to_csv(output/'turn_reachability.csv',index=False)
    if not checks.reachable.all():
        raise ValueError('At least one target lost static lane reachability')
    if (transitions.y_m<=174).any():
        raise ValueError('Trajectory review found an observed stable dual-left change within the proposed restricted segment')
    dump(output/'scope.json',{'permissions':PERMISSIONS,'restricted_y_m':[147.4,173.52],
                              'preserve_upstream_lateral_change':True,'reachable_routes':int(checks.reachable.sum()),
                              'route_checks_with_actual_start':int(checks.checked_actual_start.sum()),
                              'observed_transitions':len(transitions),
                              'observed_transition_min_y_m':float(transitions.y_m.min()),
                              'protocol_sha256':sha(PROTOCOL)})


def route_checks(run,cohort,permissions,network_path=None):
    lanes,edges,connections,_ = ex.network(network_path or run/'diagnostic.net.xml')
    # Evaluate every existing route using the lane-specific junction links
    # and the policy's permitted lateral movements, including correct destinations.
    vehicle_routes = ex.routes(run/'complete_cohort.rou.xml')
    audit = pd.read_csv(run/'input_state_audit.csv').set_index('trajectory')
    targets = json.loads((run/'restored_arrival_lanes.json').read_text('utf-8'))
    net_ok = []
    for car in cohort.itertuples():
        route = vehicle_routes[car.trajectory]
        departure_lane = audit.loc[car.trajectory,'actual_lane']
        found_start = departure_lane in lanes and lanes[departure_lane][0] in route
        if found_start:
            start = route.index(lanes[departure_lane][0])
            avail = {departure_lane}
        else:
            # Initial/internal placement preserves its historical route suffix.
            # The run-level FCD will explicitly check the actual placement.
            start = 0
            avail = {lane.get('id') for lane in edges[route[0]].findall('lane')}
        for edge,to_edge in zip(route[start:],route[start+1:]):
            lane_list = [node.get('id') for node in edges[edge].findall('lane')]
            reach = set(avail)
            for index in range(len(lane_list)):
                for a,b in zip(lane_list,lane_list[1:]):
                    if a in reach and permissions.get(a)!='changeLeft':
                        reach.add(b)
                    if b in reach and permissions.get(b)!='changeRight':
                        reach.add(a)
            avail = {f"{to_edge}_{c['toLane']}" for c in connections
                     if c['from']==edge and c['to']==to_edge and f"{edge}_{c['fromLane']}" in reach}
        expected = f'{route[-1]}_{targets[car.trajectory]}' if car.trajectory in targets else None
        net_ok.append(dict(trajectory=car.trajectory,approach=car.approach,exit_side=car.exit_side,
                           checked_actual_start=found_start,departure_lane=departure_lane,
                           target_exit_lane=expected,reachable=bool(avail) if expected is None else expected in avail))
    return pd.DataFrame(net_ok)


def tracks_for(run,rules):
    step = rules['step_s']
    sim = ex.read_simulation(run/'simulation.fcd.xml',step,None)
    return ex.trajectory_groups(ex.standard_frame(sim,LANES,step))


def seed_diagnostics(source,run,output,rules,version='v22'):
    cohort = pd.read_csv(source/'complete_cohort.csv')
    tracks = dict(observed=ex.trajectory_groups(observations(source,rules)),v21=tracks_for(source,rules))
    tracks[version] = tracks_for(run,rules)
    sections = {'split': ['y',275,-1,-31,1],**rules['diagnostics']['checkpoint_sections']}
    diag = []
    exits = {'N':rules['sections']['N']['exit'],'E':rules['sections']['E']['exit']}
    cycles = pd.read_csv(BASE/'l12_42'/'actual_signal_states.csv')
    green = cycles.state.str[4].isin(['G','g'])
    starts = cycles.loc[green & ~green.shift(fill_value=False),'time_s'].to_numpy()
    targets = json.loads((source/'restored_arrival_lanes.json').read_text('utf-8'))
    for name,group in tracks.items():
        for ident in sorted(left_ids(cohort)):
            for section,spec in {**sections,'east_exit':exits['E']}.items():
                event = ex.cross(group.get(ident),spec)
                if event:
                    cycle = int(np.searchsorted(starts,event[0],side='right')) if section=='stop' else None
                    diag.append(dict(source=name,trajectory=ident,section=section,time_s=event[0],
                                     lane=event[2],left_release_cycle=cycle,target_lane=12 if targets[ident]=='1' else 11))
    passages = pd.DataFrame(diag)
    passages['order'] = passages.groupby(['source','section']).time_s.rank(method='min').astype(int)
    passages.to_csv(output/'north_left_passages.csv',index=False)
    split_entries(tracks,targets,output,version)
    swaps = []
    for name in ('v21',version):
        for ident in sorted(left_ids(cohort)):
            t = tracks[name].get(ident)
            if t is None:
                continue
            for row in t[t.native_lane.ne(t.native_lane.shift())].itertuples():
                if row.Index==0:
                    continue
                before = t.iloc[row.Index-1].native_lane
                after = row.native_lane
                if before in LANES and after in LANES and LANES[before]!=LANES[after]:
                    swaps.append(dict(source=name,trajectory=ident,time_s=row.t,y_m=row.y,
                                      from_native=before,to_native=after,
                                      within_n_in=before.startswith('N_in_') and after.startswith('N_in_')))
    changes = pd.DataFrame(swaps,columns=['source','trajectory','time_s','y_m','from_native','to_native','within_n_in'])
    changes.to_csv(output/'north_left_swaps.csv',index=False)
    dump(output/'lane_checks.json',{'north_left_vehicles':len(targets),
                                   'n_in_swaps':changes.groupby('source').within_n_in.sum()
                                   .reindex(['v21',version],fill_value=0).astype(int).to_dict(),
                                   'early_post_gar_to_n_in_target':{
                                       name:int(((g.lane==g.target_lane)&g.section.eq('BAY')).sum())
                                       for name,g in passages.groupby('source')}})


def split_entries(tracks,targets,output,version='v22'):
    rows = []
    for name in ('v21',version):
        for ident,target in sorted(targets.items()):
            track = tracks[name][ident]
            entry = track[track.native_lane.str.startswith('N_left_entry_')].head(1)
            first = next(entry.itertuples(),None)
            last = track.iloc[-1]
            intended = 12 if target=='1' else 11
            rows.append(dict(source=name,trajectory=ident,target_left_lane=intended,
                             entry_time_s=first.t if first else None,
                             split_native_lane=first.native_lane if first else None,
                             split_left_lane=first.lane if first and pd.notna(first.lane) else None,
                             split_matches_target=bool(first and first.lane==intended),
                             final_fcd_lane=last.native_lane))
    path = output/'split_lane_entries.csv'
    with path.open('x',encoding='utf-8',newline='') as file:
        pd.DataFrame(rows).to_csv(file,index=False)


def simulate(seed,out,permissions=PERMISSIONS,version='v22'):
    rules,protocol_hash = load_protocol()
    scope = json.loads((out/'preflight/scope.json').read_text('utf-8'))
    if scope['protocol_sha256']!=protocol_hash or scope['permissions']!=permissions:
        raise ValueError('Frozen protocol or permissions changed after preflight')
    source = BASE/f'l12_{seed}'
    seed_dir = out/f'seed{seed}'
    run = seed_dir/'sim'
    run.mkdir(parents=True,exist_ok=False)
    frozen = {name:sha(source/name) for name in (*FIXED,'manifest.json','simulation.fcd.xml',
                                                  'actual_signal_states.csv','input_states.csv')}
    for name in FIXED:
        shutil.copyfile(source/name,run/name)
    patch_only_permissions(source/'diagnostic.net.xml',run/'diagnostic.net.xml',permissions)
    meta = json.loads((source/'manifest.json').read_text('utf-8'))
    for key in ('video','artifacts_sha256','simulation_checks'):
        meta.pop(key,None)
    meta[f'{version}_lane_permission_trial'] = {'source':str(source),'permissions':permissions}
    dump(run/'manifest.json',meta)
    sys.path.insert(0,str(ROOT/'src/reconstruction/demand'))
    from initialize_observed import simulate_aligned
    simulate_aligned(signal_mode='absolute_timeline',seed=seed,directory=run,require_complete=False,
                     queue_checked_north=True,initial_lane_anchors={'S1-174':'S_in_4','S1-172':'E_in_2'},
                     connector_entries=['S1-292'],queue_checked_west=True,
                     arrival_lanes=json.loads((run/'restored_arrival_lanes.json').read_text('utf-8')))
    if any(sha(source/name)!=digest for name,digest in frozen.items()):
        raise ValueError('Historical baseline changed')
    finalize(seed,out,permissions,version,frozen)


def finalize(seed,out,permissions,version,frozen):
    rules,protocol_hash = load_protocol()
    source = BASE/f'l12_{seed}'
    seed_dir = out/f'seed{seed}'
    run = seed_dir/'sim'
    scope = json.loads((out/'preflight/scope.json').read_text('utf-8'))
    meta = json.loads((run/'manifest.json').read_text('utf-8'))
    if (scope['protocol_sha256']!=protocol_hash or scope['permissions']!=permissions or
            meta.get(f'{version}_lane_permission_trial')!={'source':str(source),'permissions':permissions} or
            meta['simulation_checks']['seed']!=seed):
        raise ValueError('Candidate provenance differs from preflight')
    verify_permission_diff(source/'diagnostic.net.xml',run/'diagnostic.net.xml',permissions)
    if any(sha(run/name)!=frozen[name] for name in FIXED if name!='diagnostic.net.xml'):
        raise ValueError('Fixed candidate input differs from v21')
    adaptive = []
    if sha(run/'input_states.csv')!=frozen['input_states.csv']:
        if version!='v23':
            raise ValueError('Candidate input state audit differs from v21')
        baseline,candidate = (pd.read_csv(p/'input_states.csv',dtype=str,keep_default_na=False)
                              .set_index('trajectory').sort_index() for p in (source,run))
        dynamic_columns = ['placement','requested_lane_position_m']
        if not baseline.drop(columns=dynamic_columns).equals(candidate.drop(columns=dynamic_columns)):
            raise ValueError('Fixed observed entry requests changed')
        for ident in baseline.index[(baseline[dynamic_columns]!=candidate[dynamic_columns]).any(axis=1)]:
            before,after = (table.loc[ident,dynamic_columns].to_dict() for table in (baseline,candidate))
            if {before['placement'],after['placement']}!={'exact_snapshot','checked_upstream'}:
                raise ValueError(f'Unexpected adaptive entry change: {ident}')
            adaptive.append(dict(trajectory=ident,baseline=before,candidate=after))
    base_sig,sim_sig = (pd.read_csv(p/'actual_signal_states.csv').set_index('time_s').state for p in (source,run))
    common = sim_sig.index.intersection(base_sig.index)
    if not len(common) or not sim_sig.loc[common].equals(base_sig.loc[common]):
        raise ValueError('Candidate changed executed signals on shared clock')
    summary = evaluate_run(run,seed_dir/'evaluation')
    seed_diagnostics(source,run,seed_dir,rules,version)
    dump(seed_dir/'fixed_input_checks.json',{'baseline_sha256':frozen,'protocol_sha256':protocol_hash,
                                            'identical_executed_signal_samples':len(common),
                                            'network_diff_only':permissions,'adaptive_insertion_outcomes':adaptive})
    print(json.dumps(summary['verdict']),flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    choice = parser.add_mutually_exclusive_group(required=True)
    choice.add_argument('--preflight',action='store_true')
    choice.add_argument('--seed',type=int,choices=(42,43,44))
    choice.add_argument('--audit-existing-seed',type=int,choices=(42,43,44))
    args = parser.parse_args()
    out = args.output.resolve()
    if not out.is_relative_to(ROOT/'outputs/evaluation_validation'):
        parser.error('Use a new directory under outputs/evaluation_validation')
    if args.preflight:
        preflight(out/'preflight',load_protocol()[0])
    elif args.audit_existing_seed:
        seed = args.audit_existing_seed
        rules = load_protocol()[0]
        source = BASE/f'l12_{seed}'
        seed_dir = out/f'seed{seed}'
        targets = json.loads((source/'restored_arrival_lanes.json').read_text('utf-8'))
        split_entries({'v21':tracks_for(source,rules),'v22':tracks_for(seed_dir/'sim',rules)},targets,seed_dir)
    else:
        simulate(args.seed,out)


if __name__=='__main__':
    main()
