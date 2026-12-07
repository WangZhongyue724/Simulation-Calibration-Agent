"""Test only dual-left lane permissions on all three external north approach edges."""
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from j2_v22_lane_trial import (
    BASE, FIXED, ROOT, dump, ex, finalize, lane_transition_audit, left_ids, load_protocol,
    observations, patch_only_permissions, route_checks, sha, simulate, tracks_for,
)

PERMISSIONS = {
    'N_left_entry_3':'changeLeft', 'N_left_entry_4':'changeRight',
    'N_mid_3':'changeLeft', 'N_mid_4':'changeRight',
    'N_in_4':'changeLeft', 'N_in_5':'changeRight',
}


def preflight(output):
    rules,digest = load_protocol()
    source = BASE/'l12_42'
    output.mkdir(parents=True,exist_ok=False)
    network = output/'diagnostic.net.xml'
    patch_only_permissions(source/'diagnostic.net.xml',network,PERMISSIONS)
    cohort = pd.read_csv(source/'complete_cohort.csv')
    checks = route_checks(source,cohort,PERMISSIONS,network)
    checks.to_csv(output/'turn_reachability.csv',index=False)
    lanes,_,connections,_ = ex.network(network)
    links = {(row['from'],row['fromLane'],row['to'],row['toLane']) for row in connections}
    targets = json.loads((source/'restored_arrival_lanes.json').read_text('utf-8'))
    direct = []
    for ident,target in sorted(targets.items()):
        chain = (('N_top','2'),('N_left_entry','3' if target=='1' else '4'),
                 ('N_mid','3' if target=='1' else '4'),('N_in','4' if target=='1' else '5'),
                 ('J2_E_out',target))
        reachable = all((*a,*b) in links for a,b in zip(chain,chain[1:]))
        direct.append(dict(trajectory=ident,target_out_lane=target,reachable_directly=reachable,
                           native_chain=' > '.join('_'.join(item) for item in chain)))
    split = pd.DataFrame(direct)
    split.to_csv(output/'split_direct_reachability.csv',index=False)
    transitions,_ = lane_transition_audit(source,cohort,rules)
    obs = ex.trajectory_groups(observations(source,rules))
    section = rules['north_discharge_section']
    transitions['observed_stop_lane'] = transitions.trajectory.map(
        {i:p[2] for i in targets if (p:=ex.cross(obs[i],section))})
    transitions.to_csv(output/'observed_lane_targets.csv',index=False)
    dump(output/'scope.json',{'permissions':PERMISSIONS,'protocol_sha256':digest,
                              'restricted_segments':{name:[float(lanes[name][1][-1,1]),float(lanes[name][1][0,1])]
                                                     for name in PERMISSIONS},
                              'reachable_routes':int(checks.reachable.sum()),
                              'routes_from_actual_start':int(checks.checked_actual_start.sum()),
                              'north_left_direct_chains':int(split.reachable_directly.sum()),
                              'observed_12_to_11_stop_in_11':int(transitions.observed_stop_lane.eq(11).sum())})
    if not (checks.reachable.all() and split.reachable_directly.all() and len(split)==61):
        raise ValueError('Static route or direct split reachability failed')


def physical_gap_rows(track_sets,lengths,shape):
    # Measured centerline arc length, increasing upstream; coordinates are vehicle fronts.
    center = dict(sorted((y,x) for x,y in shape))
    ys = np.array(list(center))
    xs = np.array(list(center.values()))
    arc = np.r_[0,np.cumsum(np.hypot(np.diff(xs),np.diff(ys)))]
    rows = []
    for label,tracks in track_sets.items():
        region = pd.concat([track.loc[track.t.between(118,122.4) & track.y.between(202,241) &
                                     track.lane.eq(12)] for track in tracks.values()],ignore_index=True)
        region['station_m'] = np.interp(region.y,ys,arc)
        for t, group in region.groupby('t'):
            ordered = group.sort_values(['station_m','trajectory'])
            for front,back in zip(ordered.itertuples(),ordered.iloc[1:].itertuples()):
                if front.y>223.465 or back.y<223.465:
                    continue
                rows.append(dict(source=label,t_s=t,leader=front.trajectory,follower=back.trajectory,
                                 leader_speed_m_s=front.speed,follower_speed_m_s=back.speed,
                                 head_distance_m=back.station_m-front.station_m,
                                 bumper_gap_m=back.station_m-front.station_m-lengths[front.trajectory]))
    return pd.DataFrame(rows)


def run_diagnostics(out,seed):
    rules,_ = load_protocol()
    source = BASE/f'l12_{seed}'
    dest = out/f'seed{seed}'
    candidate = dest/'sim'
    cohort = pd.read_csv(source/'complete_cohort.csv')
    targets = left_ids(cohort)
    baseline_tracks,candidate_tracks = (tracks_for(path,rules) for path in (source,candidate))
    obs = ex.trajectory_groups(observations(source,rules))
    north = cohort.loc[cohort.approach.eq('N'),'trajectory']
    diagnostics = []
    for name,run,tracks in [('v21',source,baseline_tracks),('v23',candidate,candidate_tracks)]:
        audit = pd.read_csv(run/'input_state_audit.csv').set_index('trajectory')
        for ident in north:
            track = tracks.get(ident)
            upstream = track.loc[track.native_lane.str.startswith('N_top_')]
            first_entry = track.loc[track.native_lane.str.startswith('N_left_entry_')].t.min()
            diagnostics.append(dict(source=name,trajectory=ident,north_left=ident in targets,
                                    kind=audit.loc[ident,'kind'],
                                    insertion_delay_s=audit.loc[ident,'insertion_delay_s'],
                                    first_split_entry_s=first_entry,
                                    upstream_low_speed_s=upstream.speed.lt(.5).sum()*rules['step_s']))
    with (dest/'north_upstream_audit.csv').open('x',encoding='utf-8',newline='') as file:
        pd.DataFrame(diagnostics).to_csv(file,index=False)
    lengths = cohort.set_index('trajectory').length_m.to_dict()
    lanes,_,_,_ = ex.network(source/'diagnostic.net.xml')
    shape = np.concatenate([lanes[k][1] for k in ('N_left_entry_3',':GAR_4_0','N_mid_3')])
    sets = {name:{i:data[i] for i in targets} for name,data in
            [('observed',obs),('v21',baseline_tracks),('v23',candidate_tracks)]}
    with (dest/'gar_physical_bumper_gaps.csv').open('x',encoding='utf-8',newline='') as file:
        physical_gap_rows(sets,lengths,shape).to_csv(file,index=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--preflight',action='store_true')
    action.add_argument('--seed',type=int,choices=(42,43,44))
    action.add_argument('--finalize-seed',type=int,choices=(42,43,44))
    args = parser.parse_args()
    out = args.output.resolve()
    if not out.is_relative_to(ROOT/'outputs/evaluation_validation'):
        parser.error('Use an isolated output under outputs/evaluation_validation')
    if args.preflight:
        preflight(out/'preflight')
        return
    scope = json.loads((out/'preflight/scope.json').read_text('utf-8'))
    if scope['reachable_routes']!=310 or scope['north_left_direct_chains']!=61:
        raise ValueError('The v23 static route and split gates must pass first')
    if args.finalize_seed:
        seed = args.finalize_seed
        source = BASE/f'l12_{seed}'
        ref = ROOT/f'outputs/evaluation_validation/j2_six_stage_20261126_release/v21/seed{seed}/eval_summary.json'
        earlier = json.loads(ref.read_text('utf-8'))['meta']['input_sha256']
        if any(sha(source/name)!=digest for name,digest in earlier.items()):
            raise ValueError('Historical baseline differs from its frozen evaluation')
        frozen = {name:sha(source/name) for name in (*FIXED,'manifest.json','simulation.fcd.xml',
                                                     'actual_signal_states.csv','input_states.csv')}
        finalize(seed,out,PERMISSIONS,'v23',frozen)
        run_diagnostics(out,seed)
    else:
        simulate(args.seed,out,PERMISSIONS,'v23')
        run_diagnostics(out,args.seed)


if __name__=='__main__':
    main()
