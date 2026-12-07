"""Supplemental speed and longitudinal-position checks for archived runs."""
from collections import defaultdict
from pathlib import Path

import numpy as np
import pandas as pd

from src.calibration.evaluation.demand_metrics import common_checkpoint_audit
from src.calibration.evaluation.network_metrics import load_reference, project

DEFAULT_REFERENCE = Path(__file__).resolve().parents[3]/'configs/calibration/j2_behavior_diagnostics.json'
SIDES = ('observed','simulated')


def errors(values):
    values = np.asarray(values,dtype=float)
    absolute = np.abs(values)
    return dict(n=len(values),bias=float(values.mean()) if len(values) else None,
                mae=float(absolute.mean()) if len(values) else None,
                rmse=float(np.sqrt(np.mean(values**2))) if len(values) else None,
                abs_p90=float(np.quantile(absolute,.9)) if len(values) else None)


def sustained(ticks, mask, samples):
    """Return the first index of a continuous qualifying run."""
    indexes = np.flatnonzero(mask)
    if not len(indexes):
        return None
    runs = np.split(indexes,np.flatnonzero(np.diff(ticks[indexes])!=1)+1)
    return next((int(r[0]) for r in runs if len(r)>=samples),None)


def stopline_distances(track, spec):
    a,b = np.asarray(spec['line'],dtype=float)
    tangent = (b-a)/np.linalg.norm(b-a)
    normal = np.array([-tangent[1],tangent[0]])
    normal *= 1 if normal @ spec['travel_direction'] > 0 else -1
    offset = track[['x','y']].to_numpy()-a
    return offset@normal, (offset@tangent >= -1.) & (offset@tangent <= np.linalg.norm(b-a)+1.)


def startup_event(track, spec, cycle, config, step):
    if track is None:
        return None,'track_missing',False
    start,end = cycle['start_s'],cycle['green_end_s']
    t = track.t.to_numpy()
    speed = track.speed.to_numpy()
    distance,lateral = stopline_distances(track,spec)
    near = lateral & (distance<=0) & (distance>=-config['upstream_distance_m'])
    ticks = np.rint(t/step).astype(int)
    before = (t<start-1e-8) & (t>=start-config['min_stopped_s']-step-1e-8)
    samples = int(np.ceil(config['min_stopped_s']/step-1e-8))+1
    queued = before & near & (speed<config['stationary_speed_mps'])
    last = np.flatnonzero(before)
    queued_at_start = (len(last)>=samples and t[last[-1]]>=start-step-1e-8 and
                       np.all(queued[last[-samples:]]) and np.all(np.diff(ticks[last[-samples:]])==1))
    if not queued_at_start:
        return None,'no_verified_stop_at_green_start',False
    eligible = (t>=start-1e-8) & (t<end-1e-8) & near & (speed>=config['moving_speed_mps'])
    required = int(np.ceil(config['min_moving_s']/step-1e-8))+1
    i = sustained(ticks,eligible,required)
    return (float(t[i]),'measured',True) if i is not None else (None,'no_sustained_start_during_green',True)


def paired_profiles(obs, sim, obs_start, sim_start, duration, step):
    offsets = np.arange(int(np.floor(duration/step+1e-8))+1)
    def profile(track,t0):
        return track.set_index('tick').speed.reindex(round(t0/step)+offsets).to_numpy()
    # Requiring a continuous prefix also avoids jumping over a trajectory gap.
    def pairs(a,b):
        valid = np.isfinite(a)&np.isfinite(b)
        n = int(np.flatnonzero(~valid)[0]) if not valid.all() else len(valid)
        return list(zip(a[:n],b[:n]))
    observed = profile(obs,obs_start)
    return (pairs(observed,profile(sim,sim_start)),pairs(observed,profile(sim,obs_start)))


def startup_audit(tracks, people, signal, config, step, window):
    rule = config['startup']
    movements = defaultdict(list)
    for i,car in people.items():
        movements[f"{car['approach']}_to_{car['exit_side']}"].append(i)
    events, profiles = [], []
    for tls, controller in signal.get('controllers',{}).items():
        cycles = controller['phase_onset_sync_offset'].get('cycles',[])
        for cyc in cycles:
            if cyc['start_s'] < window[0]+rule['min_stopped_s'] or cyc['green_end_s']>window[1]:
                continue
            movement = cyc['movement']
            for ident in movements.get(movement,[]):
                spec = config['stoplines'].get(people[ident]['approach'])
                if spec is None:
                    continue
                obs,sim = (tracks[s].get(ident) for s in SIDES)
                a,ar,aq = startup_event(obs,spec,cyc,rule,step)
                b,br,bq = startup_event(sim,spec,cyc,rule,step)
                if not (aq or bq):
                    continue
                key = dict(trajectory=ident,movement=movement,controller=tls,cycle=cyc['cycle'],
                           green_start_s=cyc['start_s'])
                events.append(dict(**key,observed_queued=aq,simulated_queued=bq,
                                   observed_start_s=a,simulated_start_s=b,
                                   observed_reason=ar,simulated_reason=br,start_error_s=b-a if a is not None and b is not None else None))
                if a is None or b is None:
                    continue
                tail = min(cyc['green_end_s']-a,cyc['green_end_s']-b,rule['post_start_s'])
                aligned,clock = paired_profiles(obs,sim,a,b,tail,step)
                for k in range(max(len(aligned),len(clock))):
                    oa,sa = aligned[k] if k<len(aligned) else (None,None)
                    oc,sc = clock[k] if k<len(clock) else (None,None)
                    profiles.append(dict(**key,elapsed_s=k*step,observed_mps=oa if oa is not None else oc,
                                         onset_aligned_simulated_mps=sa,same_clock_simulated_mps=sc,
                                         onset_aligned_error_mps=sa-oa if sa is not None else None,
                                         same_clock_error_mps=sc-oc if sc is not None else None))
    columns = ['trajectory','movement','controller','cycle','green_start_s','observed_queued','simulated_queued',
               'observed_start_s','simulated_start_s','observed_reason','simulated_reason','start_error_s']
    events = pd.DataFrame(events,columns=columns)
    profiles = pd.DataFrame(profiles,columns=columns[:5]+['elapsed_s','observed_mps','onset_aligned_simulated_mps',
        'same_clock_simulated_mps','onset_aligned_error_mps','same_clock_error_mps'])
    def summarize(rows, data):
        a = rows.observed_start_s.notna()
        b = rows.simulated_start_s.notna()
        obs_n = int(a.sum())
        return dict(observed_queued=int(rows.observed_queued.sum()),simulated_queued=int(rows.simulated_queued.sum()),
                    observed_starts=obs_n,simulated_starts=int(b.sum()),paired_starts=int((a&b).sum()),
                    observed_start_pair_coverage=float((a&b).sum()/obs_n) if obs_n else None,
                    observed_only_starts=int((a&~b).sum()),simulated_only_starts=int((b&~a).sum()),
                    start_offset_s=errors(rows.start_error_s.dropna()),
                    onset_aligned_speed_mps=errors(data.onset_aligned_error_mps.dropna()),
                    same_clock_speed_mps=errors(data.same_clock_error_mps.dropna()))
    summary = summarize(events,profiles)
    summary['by_movement'] = {m:summarize(rows,profiles[profiles.movement.eq(m)])
                              for m,rows in events.groupby('movement')}
    summary['status'] = 'measured' if summary['paired_starts'] else 'unverified_no_paired_queue_starts'
    return summary,events,profiles


def lane_positions(observed, simulated, lanes, routes, people, config, events):
    rules = config['position_match']
    columns = ['trajectory','movement','t','observed_lane','simulated_lane','status','state',
               'observed_station_m','simulated_station_m','longitudinal_error_m']
    cohorts = {i:car for i,car in people.items() if car['approach'] in config['position_edges']}
    observables = observed[observed.trajectory.isin(cohorts)].copy()
    sim = simulated.set_index(['trajectory','tick'])
    starts = {i:r.observed_start_s.dropna().tolist() for i,r in events.groupby('trajectory')}
    parts = []
    for ident,rows in observables.groupby('trajectory'):
        car = cohorts[ident]
        approach = car['approach']
        eligible = set(config['position_edges'][approach]) & set(routes.get(ident,()))
        options = [(name,shape) for name,(edge,shape) in lanes.items() if edge in eligible]
        if not options:
            continue
        xy = rows[['x','y']].to_numpy()
        projections = [project(xy,shape) for _,shape in options]
        distance = np.column_stack([v[1] for v in projections])
        station = np.column_stack([v[0] for v in projections])
        indexes = np.arange(len(rows))
        match = distance.argmin(axis=1)
        shortest = distance[indexes,match]
        s_obs = station[indexes,match]
        selected = np.array([n for n,_ in options])[match]
        lengths = np.array([np.linalg.norm(np.diff(shape,axis=0),axis=1).sum() for _,shape in options])[match]
        margin = (np.partition(distance,1,axis=1)[:,1]-shortest if len(options)>1 else np.full(len(rows),np.inf))
        # Outside the registered approach geometry never enters the lane-comparison denominator.
        in_scope = shortest <= rules['max_lateral_distance_m']
        guard = rules['endpoint_guard_m']
        confident = in_scope & (margin>=rules['min_runner_up_margin_m']) & (s_obs>=guard) & (s_obs<=lengths-guard)
        other = sim.reindex(pd.MultiIndex.from_frame(rows[['trajectory','tick']]))
        lane = other.native_lane.to_numpy()
        has_sim = other.t.notna().to_numpy()
        match_lane = np.equal(lane,selected) & confident & has_sim
        s_sim = np.full(len(rows),np.nan)
        for native in np.unique(selected[match_lane]):
            subset = match_lane & (selected==native)
            projected, residual = project(other.loc[subset,['x','y']].to_numpy(),lanes[native][1])
            s_sim[subset] = np.where(residual<=rules['max_lateral_distance_m'],projected,np.nan)
        states = np.where(rows.speed.to_numpy()<config['startup']['stationary_speed_mps'],'stopped','moving')
        for t in starts.get(ident,()):
            states[(rows.t.to_numpy()>=t) & (rows.t.to_numpy()<=t+config['startup']['post_start_s'])] = 'startup'
        statuses = np.select([~confident,~has_sim,~match_lane,np.isnan(s_sim)],
                             ['ambiguous_or_seam','no_same_tick','different_lane','simulation_off_centerline'],default='paired')
        part = pd.DataFrame(dict(trajectory=ident,movement=f"{approach}_to_{car['exit_side']}",
                                 t=rows.t.to_numpy(),observed_lane=np.where(confident,selected,None),
                                 simulated_lane=lane,status=statuses,state=states,
                                 observed_station_m=np.where(confident,s_obs,np.nan),simulated_station_m=s_sim,
                                 longitudinal_error_m=s_sim-s_obs))
        parts.append(part.loc[in_scope,columns])
    result = pd.concat(parts,ignore_index=True) if parts else pd.DataFrame(columns=columns)
    def summarize(rows):
        measured = rows.longitudinal_error_m.dropna()
        return dict(**errors(measured),coverage=len(measured)/len(rows) if len(rows) else None,
                    observed_in_scope=len(rows),paired_vehicles=int(rows.loc[rows.status.eq('paired'),'trajectory'].nunique()),
                    status_counts=rows.status.value_counts().to_dict())
    summary = summarize(result)
    summary['by_state'] = {str(k):summarize(g) for k,g in result.groupby('state')}
    summary['by_movement'] = {str(k):summarize(g) for k,g in result.groupby('movement')}
    summary['by_observed_lane'] = {str(k):summarize(g) for k,g in result.groupby('observed_lane')}
    summary['status'] = 'measured' if summary['n'] else 'unverified_no_same_lane_pairs'
    return summary,result


def evaluate_behavior_diagnostics(lanes, frames, tracks, raw_observed, cohort, routes, signal, step, reference):
    config, meta = load_reference(reference)
    if not config:
        return dict(reference=meta,status='unverified_missing_reference'),{}
    start,end = config['scope_window_s']
    people = cohort.set_index('trajectory').to_dict('index')
    eligible = {i for i,row in people.items() if row.get('input_source')!='initial_snapshot'}
    source_tracks = {**tracks,'observed':{i:g.sort_values('t') for i,g in raw_observed.groupby('trajectory')}}
    checkpoints = common_checkpoint_audit(config['common_checkpoints'],source_tracks,people,eligible,start,end,
                                          config.get('max_crossing_sample_gap_s',step+1e-6),include_speed_samples=True)
    crossings = [dict(approach=row['approach'],exit_side=people[item['trajectory']]['exit_side'],**item)
                 for row in checkpoints['by_approach'] for item in row['details']]
    checkpoint_csv = pd.DataFrame(crossings,columns=['approach','exit_side','trajectory','observed_time_s','simulated_time_s',
                                                    'observed_speed_mps','simulated_speed_mps','time_error_s','speed_error_mps'])
    checkpoints['speed_error_mps'] = errors(checkpoint_csv.speed_error_mps)
    checkpoints['by_movement'] = {f'{a}_to_{b}':dict(speed_error_mps=errors(rows.speed_error_mps),
                                                   time_error_s=errors(rows.time_error_s))
                                  for (a,b),rows in checkpoint_csv.groupby(['approach','exit_side'])}
    for row in checkpoints['by_approach']:
        row.pop('details')
        obs = row['observed']
        row['coverage_of_observed'] = row['paired']/obs if obs else None
    startup,events,profiles = startup_audit(tracks,people,signal,config,step,(start,end))
    observed = frames['observed'].loc[frames['observed'].t.between(start,end)]
    simulated = frames['simulated'].loc[frames['simulated'].t.between(start,end)]
    position,pairs = lane_positions(observed,simulated,lanes,routes,people,config,events)
    return (dict(status='diagnostic_only',reference=meta,window_s=[start,end],
                 signal_evidence='candidate_program_green_windows',common_checkpoint_speed=checkpoints,
                 queued_startup_speed=startup,same_lane_longitudinal_position=position),
            dict(behavior_checkpoint_speeds=checkpoint_csv,behavior_startup_events=events,
                 behavior_startup_speeds=profiles,behavior_longitudinal_positions=pairs))
