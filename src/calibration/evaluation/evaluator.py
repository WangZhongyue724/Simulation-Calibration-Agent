"""Read a completed J2 run and write a new, protocol-bound evaluation package."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from src.calibration.evaluation import extractors as ex
from src.calibration.evaluation.behavior_diagnostics import (
    DEFAULT_REFERENCE as DEFAULT_BEHAVIOR_REFERENCE, evaluate_behavior_diagnostics,
)
from src.calibration.evaluation.demand_metrics import (
    DEFAULT_REFERENCE as DEFAULT_DEMAND_REFERENCE, evaluate_demand_and_validity, read_observation,
)
from src.calibration.evaluation.network_metrics import (
    DEFAULT_REFERENCE, evaluate_network_reconstruction, load_reference, read_start_lanes,
)
from src.calibration.evaluation.signal_metrics import (
    DEFAULT_REFERENCE as DEFAULT_SIGNAL_REFERENCE, evaluate_signal_timing, strict_failures as signal_failures,
)
from src.calibration.j2_evaluator import ROOT, dump, sha

PROTOCOL = Path(__file__).with_name('protocol.json')
STAGES = (
    '1_network_reconstruction', '2_demand_and_initial_state', '3_signal_timing_inference',
    '4_safety_and_alignment', '5_behavior_calibration', '6_independent_validation',
)
INPUTS = ('manifest.json','complete_cohort.csv','post_entry_observed_trajectories.csv',
          'diagnostic.net.xml','complete_cohort.rou.xml','simulation.fcd.xml','input_state_audit.csv',
          'input_states.csv','actual_signal_states.csv','candidate_tls_timeline.csv','tripinfo.xml','run.log')


def load_protocol(path=PROTOCOL):
    data = path.read_bytes()
    rules = json.loads(data)
    specs = rules['objectives']
    expected = {'travel_time_mae_s','queue_length_mae_veh','cumulative_discharge_mae_veh'}
    if set(specs)!=expected or not all(math.isfinite(s['weight']) and s['weight']>=0 and
                                      math.isfinite(s['scale']) and s['scale']>0 for s in specs.values()):
        raise ValueError('Invalid frozen objective definition')
    if not math.isclose(sum(s['weight'] for s in specs.values()),1,abs_tol=1e-12):
        raise ValueError('Objective weights must sum to one')
    if rules['truncation']!='report_exclude_incomplete':
        raise ValueError('Unsupported truncation policy')
    return rules,hashlib.sha256(data).hexdigest()


def verdict(failures, values, rules):
    reasons = [{'stage':stage,'detail':detail} for stage in STAGES for detail in failures.get(stage, [])]
    valid = not reasons and all(values.get(key) is not None and math.isfinite(values[key])
                                for key in rules['objectives'])
    first = reasons[0]['stage'] if reasons else None
    return dict(hard_gates_passed=not reasons,objective_valid=valid,
                total_score=sum(values[k]*s['weight']/s['scale'] for k,s in rules['objectives'].items()) if valid else None,
                first_failed_stage=first,blocking_reasons=reasons,
                routing_hint=first or ('review_diagnostics' if valid else STAGES[4]))


def paths_and_bar(cohort, routes, net, cfg):
    lanes,edges,connections,_ = net
    graph = {(link['from'],link['to']) for link in connections}
    broken = sorted({(a,b) for route in routes.values() for a,b in zip(route,route[1:])
                     if (a,b) not in graph or a not in edges or b not in edges})
    coverage, identity = set(),set()
    for car in cohort.itertuples():
        route = routes.get(car.trajectory,[])
        movement=(f'{car.approach}_in',f'J2_{car.exit_side}_out')
        if any((a,b)==movement for a,b in zip(route,route[1:])):
            identity.add(car.trajectory)
        if movement in graph:
            coverage.add(movement)
    movements = set(zip(cohort.approach,cohort.exit_side))
    bars = {}
    for side,line in cfg['stoplines'].items():
        ends = np.array([shape[-1] for edge,shape in lanes.values() if edge==f'{side}_in'])
        bars[side] = dict(evidence=cfg['stopline_evidence'][side],
                          max_offset_m=float(ex.distance(ends,np.asarray(line),infinite=True).max()) if len(ends) else None)
    return len(coverage)/len(movements),broken,identity,bars


def safe_audit(run, checks):
    command = checks.get('command',[])
    option = '--time-to-teleport'
    timeout = float(command[command.index(option)+1]) if option in command else None
    log = (run/'run.log').read_text(encoding='utf-8',errors='replace')
    trip_rows = ET.parse(run/'tripinfo.xml').getroot().findall('tripinfo')
    trips = [t.get('id') for t in trip_rows if float(t.get('arrival','-1'))>=0]
    collision_log = len(re.findall(r'\b(?:collision with|collision between|collision at)\b',log,re.I))
    teleport_log = len(re.findall(r'\b(?:starting teleport|teleporting vehicle)\b',log,re.I))
    return dict(completed_ids=trips,completed=checks.get('completed'),
                collisions=max(len(checks.get('collision_events',[])),collision_log),
                teleports=max(len(checks.get('teleport_events',[])),teleport_log),
                teleport_check_effective='teleport_events' in checks and bool(command),
                collision_check_effective='collision_events' in checks and bool(command),
                congestion_timeout_teleport_enabled=timeout is None or timeout>0,
                junction_collision_check_explicit='--collision.check-junctions' in command,
                unfinished_ids=checks.get('unfinished_route_ids'))


def vehicle_rows(cohort, tracks, rules):
    rows,missing = [],[]
    horizon = rules['exit_horizon_s']
    for car in cohort.itertuples():
        ident = car.trajectory
        source = [tracks[k].get(ident) for k in ('observed','simulated')]
        south = {side:spec for side,*spec in rules['legacy_south_exit_gates']}
        out = south[car.exit_side] if car.approach=='S' else rules['sections'][car.exit_side]['exit']
        exits = [ex.cross(track,out,horizon) for track in source]
        group = f'{car.approach}_to_{car.exit_side}'
        row = dict(trajectory=ident,group=group,approach=car.approach,exit_side=car.exit_side,
                   obs_exit_s=exits[0][0] if exits[0] else None,sim_exit_s=exits[1][0] if exits[1] else None,
                   scoped_observed_samples=0,shared_scope_observed_samples=0,paired_samples=0)
        row['exit_error_s'] = exits[1][0]-exits[0][0] if all(exits) else None
        for label, event in zip(('observed','simulated'), exits):
            if event is None:
                missing.append(dict(trajectory=ident,source=label,reason='exit_missing_or_window_truncated',
                                    lifecycle='after_last',sample_count=0))
        if group in rules['travel_groups'] and car.input_source!='initial_snapshot':
            section = rules['entry_sections'][car.approach]
            entry = [ex.cross(track,section,horizon) for track in source]
            row['travel_eligible'] = bool(entry[0] and exits[0] and entry[0][0]<exits[0][0])
            if row['travel_eligible']:
                row['obs_travel_s'] = exits[0][0]-entry[0][0]
                if entry[1] and exits[1] and entry[1][0]<exits[1][0]:
                    row['sim_travel_s'] = exits[1][0]-entry[1][0]
                    row['travel_error_s'] = row['sim_travel_s']-row['obs_travel_s']
        obs,sim = source
        if obs is not None:
            obs = obs[obs.t.le(exits[0][0] if exits[0] else horizon)]
            if sim is None:
                sim = obs.iloc[:0]
            sim = sim[sim.t.le(exits[1][0] if exits[1] else horizon)]
            joined = obs.merge(sim,on='tick',suffixes=('_obs','_sim'))
            eligible_samples = obs.t.le(exits[1][0]).sum() if exits[1] else len(obs)
            row.update(scoped_observed_samples=len(obs),shared_scope_observed_samples=int(eligible_samples),
                       paired_samples=len(joined))
            if len(joined):
                row['speed_mae_m_s'] = float((joined.speed_sim-joined.speed_obs).abs().mean())
                row['position_rmse_m'] = float(np.sqrt(((joined.x_sim-joined.x_obs)**2+
                                                        (joined.y_sim-joined.y_obs)**2).mean()))
            unmatched = obs[~obs.tick.isin(sim.tick)]
            counts = {'before_first':len(unmatched)} if sim.empty else {
                'before_first':int(unmatched.tick.lt(sim.tick.min()).sum()),
                'in_scope_gap':int(unmatched.tick.between(sim.tick.min(),sim.tick.max()).sum()),
                'after_last':int(unmatched.tick.gt(sim.tick.max()).sum())}
            justified = int(unmatched.t.gt(exits[1][0]).sum()) if exits[1] else 0
            if justified:
                counts['after_last'] -= justified
                missing.append(dict(trajectory=ident,source='simulated',reason='verified_earlier_exit',
                                    lifecycle='after_last',sample_count=justified))
            for label,count in counts.items():
                if count:
                    missing.append(dict(trajectory=ident,source='simulated',reason='no_matching_tick',
                                        lifecycle=label,sample_count=count))
        rows.append(row)
    return pd.DataFrame(rows),pd.DataFrame(missing,columns=['trajectory','source','reason','lifecycle','sample_count'])


def group_behavior(pairs, passages, tracks, left, rules):
    cfg = rules['diagnostics']
    result = {}
    for name, rows in pairs.groupby('group'):
        result[name] = dict(exit_error=ex.summarize_errors(rows.exit_error_s.dropna()),
                            speed_mae_m_s=rows.speed_mae_m_s.mean() if 'speed_mae_m_s' in rows else None,
                            position_rmse_m=float(np.sqrt((rows.position_rmse_m**2).mean()))
                            if 'position_rmse_m' in rows else None)
    ordering = {}
    for name,spec in cfg['checkpoint_sections'].items():
        series = []
        for source in ('observed','simulated'):
            series.append({i:event[0] for i in left if (event:=ex.cross(tracks[source].get(i),spec))})
        count,n = ex.inversion_count(*series)
        ordering[name] = dict(inversions=int(count),paired_vehicles=n)
    matched = [i for i in left if all(passages[s].get(i) and passages[s][i][2] in (11,12)
                                      for s in passages)]
    count = sum(passages['observed'][i][2]==passages['simulated'][i][2] for i in matched)
    lanes = {}
    selected = pairs.set_index('trajectory')
    for lane in (11,12):
        ids = [i for i in matched if passages['observed'][i][2]==lane]
        values = selected.loc[ids,'exit_error_s']
        lanes[str(lane)] = dict(sample_n=len(ids),early=int(values.le(-cfg['cross_cycle_s']).sum()),
                                late=int(values.ge(cfg['cross_cycle_s']).sum()))
    return result,ordering,dict(matches=int(count),paired=len(matched),
                                rate=count/len(matched) if matched else None),lanes


def snapshots(frames, events, cohort, step, offsets):
    dimensions = cohort.set_index('trajectory')[['length_m','width_m','approach']]
    output = []
    for source, frame in frames.items():
        for event in events:
            x0,x1,y0,y1 = event['roi']
            for offset in offsets:
                tick = round((event['t_s']+offset)/step)
                rows = frame.loc[frame.tick.eq(tick) & frame.x.between(x0-5,x1+5) &
                                 frame.y.between(y0-5,y1+5)].copy()
                rows = rows.join(dimensions,on='trajectory',how='inner')
                rows['angle_rad'] = rows.heading.where(np.isfinite(rows.heading)).fillna(rows.approach.map(
                    {'N':-math.pi/2,'S':math.pi/2,'E':math.pi,'W':0}))
                output.append(rows.assign(source=source,event_id=event['id'],frame_offset_s=offset)[
                    ['source','event_id','frame_offset_s','trajectory','x','y','speed','angle_rad','length_m','width_m']])
    return pd.concat(output,ignore_index=True) if output else pd.DataFrame(
        columns=['source','event_id','frame_offset_s','trajectory','x','y','speed','angle_rad','length_m','width_m'])


def json_values(obj):
    if isinstance(obj,dict):
        return {str(k):json_values(v) for k,v in obj.items()}
    if isinstance(obj,(tuple,list)):
        return [json_values(v) for v in obj]
    if isinstance(obj,np.generic):
        return json_values(obj.item())
    if isinstance(obj,float) and not math.isfinite(obj):
        return None
    return obj


def evaluate_run(run, output, protocol_path=PROTOCOL, *,
                 network_ref=DEFAULT_REFERENCE, strict_network_gates=False,
                 signal_ref=DEFAULT_SIGNAL_REFERENCE, strict_signal_gates=False,
                 demand_ref=DEFAULT_DEMAND_REFERENCE, strict_demand_gates=False,
                 behavior_ref=DEFAULT_BEHAVIOR_REFERENCE):
    run,output,protocol_path = Path(run).resolve(),Path(output).resolve(),Path(protocol_path).resolve()
    if output.is_relative_to(run) or output.exists():
        raise ValueError('Evaluation output must be a new directory outside the source run')
    rules,digest = load_protocol(protocol_path)
    obs_dir = ROOT/rules['observation']['source']
    if output.is_relative_to(obs_dir):
        raise ValueError('Evaluation output cannot be in the observation source')
    hashes = {name:sha(run/name) for name in INPUTS}
    observation_hashes = {name:sha(obs_dir/name) for name in rules['observation']['sha256']}
    if observation_hashes!=rules['observation']['sha256']:
        raise ValueError('Frozen observational input mismatch')
    cohort = pd.read_csv(obs_dir/'complete_cohort.csv')
    if cohort.trajectory.duplicated().any():
        raise ValueError('Duplicate observed vehicle identifier')
    ids = set(cohort.trajectory)
    source_meta = json.loads((run/'manifest.json').read_text('utf-8'))
    checks = source_meta.get('simulation_checks',{})
    step = rules['step_s']
    cfg = rules['diagnostics']
    gates = rules['hard_gates']
    lane_codes = {**rules['queue']['simulated_lane_codes'],**rules['discharge_internal_lanes'],**cfg['gap_lanes']}
    obs = ex.read_observed(obs_dir/'post_entry_observed_trajectories.csv',rules['observation']['origin_unix_ms'])
    sim = ex.read_simulation(run/'simulation.fcd.xml',step,None,include_heading=True)
    frames = dict(observed=ex.standard_frame(obs,None,step),simulated=ex.standard_frame(sim,lane_codes,step))
    tracks = {label:ex.trajectory_groups(frame) for label,frame in frames.items()}
    net = ex.network(run/'diagnostic.net.xml')
    routes = ex.routes(run/'complete_cohort.rou.xml')
    route_cov,broken,identity,bars = paths_and_bar(cohort,routes,net,cfg)
    residuals = pd.DataFrame([row for label,frame in frames.items()
                             for row in ex.lane_residuals(frame,net[0],routes,label)])
    gap = ex.gap_series(frames['observed'],cohort,cfg,step).merge(
        ex.gap_series(frames['simulated'],cohort,cfg,step),on='tick',suffixes=('_obs','_sim'))
    gap['excess_m'] = gap.net_gap_m_sim-gap.net_gap_m_obs
    peak_gap = gap.sort_values(['excess_m','tick'],ascending=[False,True]).iloc[0] if len(gap) else None
    over = gap.loc[gap.excess_m.gt(gates['max_gar_gap_excess_m']),'tick'].sort_values()
    gap_duration = float(over.groupby(over.diff().ne(1).cumsum()).size().max()*step) if len(over) else 0.
    anchor = gap.loc[gap.tick.eq(round(cfg['garage_evidence_time_s']/step))]
    pairs,unpaired = vehicle_rows(cohort,tracks,rules)
    pairs['travel_error_s'] = pairs.get('travel_error_s',np.nan)
    left = sorted(cohort.loc[cohort.approach.eq('N')&cohort.exit_side.eq('E'),'trajectory'])
    passages = {s:{i:ex.cross(group.get(i),rules['north_discharge_section']) for i in left}
                for s,group in tracks.items()}
    for source,p in passages.items():
        pairs[f'{source}_near_lane'] = pairs.trajectory.map({i:e[2] for i,e in p.items() if e})
    dyn = [ex.dynamic(frame,cohort,passages[label],rules) for label,frame in frames.items()]
    times,lanes,q_obs,d_obs = dyn[0]
    q_sim,d_sim = dyn[1][2:]
    queue = pd.DataFrame([dict(time_s=t,lane=lane,observed=q_obs[i,j],simulated=q_sim[i,j],
                               error=q_sim[i,j]-q_obs[i,j])
                          for i,t in enumerate(times) for j,lane in enumerate(lanes)])
    discharge = queue[['time_s','lane']].assign(observed=d_obs.ravel(),simulated=d_sim.ravel())
    discharge['error'] = discharge.simulated-discharge.observed
    stop_events = {source:{car.trajectory:ex.stop_cross(track.get(car.trajectory),
                                                      cfg['stoplines'][car.approach],car.approach)
                          for car in cohort.itertuples()}
                   for source,track in tracks.items()}
    for source in stop_events:
        stop_events[source].update(passages[source])
    signals = pd.read_csv(run/'actual_signal_states.csv')
    links = [link for link in net[2] if link.get('tl')=='J2']
    width = max(int(c['linkIndex']) for c in links)+1
    signal_ok = (len(signals)>0 and signals.state.str.fullmatch(f'[rRyYgGsuoO]{{{width}}}').all() and
                 np.allclose(signals.time_s.to_numpy(),np.arange(len(signals))*step,atol=1e-7,rtol=0))
    cycles,red = ex.timing_rows(stop_events,tracks,cohort,links,signals,cfg,rules['exit_horizon_s']) if signal_ok else ([],[])
    conflict = ex.protected_conflicts(signals.state,links,net[3]) if signal_ok else None
    cyc = pd.DataFrame(cycles)
    if len(cyc):
        cols = ['movement','lane','cycle','start_s','end_s','right_censored']
        cyc = cyc[cyc.source.eq('observed')].drop(columns='source').merge(
            cyc[cyc.source.eq('simulated')].drop(columns='source'),on=cols,suffixes=('_obs','_sim'))
        for name in ('first_start_s','first_cross_s','last_cross_s','count','saturation_headway_s'):
            cyc[f'{name}_error'] = pd.to_numeric(cyc[f'{name}_sim'])-pd.to_numeric(cyc[f'{name}_obs'])
    audit = pd.read_csv(run/'input_state_audit.csv')
    extended_network = evaluate_network_reconstruction(
        run/'diagnostic.net.xml',
        {'trajectories':frames['observed'], 'cohort':cohort, 'routes':routes,
         'start_lanes':read_start_lanes(run/'input_states.csv')},
        {'trajectories':frames['simulated'].assign(lane=frames['simulated'].native_lane),
         'signals':signals if signal_ok else None},
        reference_config=network_ref)
    extended_network['strict_gates_enabled'] = strict_network_gates
    extended_signal = evaluate_signal_timing(
        run/'diagnostic.net.xml', obs_data={'trajectories':frames['observed'], 'routes':routes},
        sim_outputs={'trajectories':frames['simulated'], 'signals':signals if signal_ok else None,
                     'candidate_timeline':pd.read_csv(run/'candidate_tls_timeline.csv')},
        reference_config=signal_ref)
    extended_signal['strict_gates_enabled'] = strict_signal_gates
    demand_config,_ = load_reference(demand_ref)
    demand_obs,demand_evidence = read_observation(obs_dir,demand_config,clipped=frames['observed'],cohort=cohort,
        origin=rules['observation']['origin_unix_ms'],dataset_id=rules['observation']['dataset_id'])
    demand = evaluate_demand_and_validity(
        run/'diagnostic.net.xml',run/'complete_cohort.rou.xml',
        dict(trajectories=demand_obs,trajectory_evidence=demand_evidence,cohort=cohort,
             input_states=pd.read_csv(run/'input_states.csv')),
        dict(trajectories=frames['simulated'],input_audit=audit,tripinfo_path=run/'tripinfo.xml',
             log_path=run/'run.log',checks=checks),reference_config=demand_ref)
    demand_meta = {k:demand[k] for k in ('reference','thresholds')}
    demand_meta['strict_gates_enabled'] = strict_demand_gates
    demand_input = dict(**demand['transport_input_consistency'],**demand_meta,
                        gates=[r for r in demand['gates'] if r['stage']==2],
                        run_validity_summary=dict(stage=STAGES[3],
                            completion_rate=demand['run_validity']['vehicle_completion_rate']['completion_rate'],
                            **{key:demand['run_validity']['collisions_and_teleports'][key] for key in ('collisions','teleports')}))
    demand_safety = dict(**demand['run_validity'],**demand_meta,gates=[r for r in demand['gates'] if r['stage']==4])
    behavior,behavior_tables = evaluate_behavior_diagnostics(
        net[0],frames,tracks,demand_obs,cohort,routes,extended_signal,step,behavior_ref)
    starts = audit[audit.kind.eq('initial')]
    a_lookup = audit.drop_duplicates('trajectory').set_index('trajectory')
    travel_diag,valid_travel = {},0
    for group in rules['travel_groups']:
        g = pairs[pairs.group.eq(group)]
        stat = ex.summarize_errors(g.travel_error_s.dropna())
        stat['eligible'] = int(g.travel_eligible.eq(True).sum())
        stat['excluded_incomplete'] = stat['eligible']-stat['n']
        travel_diag[group] = stat
        valid_travel += stat['n']
    eligible = sum(stat['eligible'] for stat in travel_diag.values())
    values = dict(travel_time_mae_s=float(np.mean([v['mae'] for v in travel_diag.values()]))
                  if all(v['mae'] is not None for v in travel_diag.values()) else None,
                  queue_length_mae_veh=float(queue.error.abs().mean()),
                  cumulative_discharge_mae_veh=float(discharge.error.abs().mean()))
    groups,ordering,near,cross_cycles = group_behavior(pairs,passages,tracks,left,rules)
    delays = audit.loc[~audit.kind.eq('initial'),'insertion_delay_s'].dropna()
    entry_errors = []
    for car in cohort[cohort.input_source.eq('boundary_crossing')].itertuples():
        section = rules['sections'][car.approach]['entry']
        a,b = [ex.cross(group.get(car.trajectory),section) for group in tracks.values()]
        # The clipped observation may begin at the first sample after the true input gate.
        event_t = a[0] if a else (a_lookup.at[car.trajectory,'observed_crossing_s']
                                   if car.trajectory in a_lookup.index else np.nan)
        method = 'interpolated_crossing' if b else 'no_crossing'
        simulated_t = b[0] if b else None
        if b is None and car.trajectory in a_lookup.index:
            axis,coord,direction,low,high = section
            row = a_lookup.loc[car.trajectory]
            lateral = row['actual_'+('y' if axis=='x' else 'x')]
            if low<=lateral<=high and direction*(row['actual_'+axis]-coord)>=0:
                simulated_t = row.actual_input_time_s
                method = 'first_inserted_inside_boundary'
        if simulated_t is not None and pd.notna(event_t):
            entry_errors.append(dict(trajectory=car.trajectory,approach=car.approach,
                                     observed_t=event_t,sim_t=simulated_t,error_s=simulated_t-event_t,
                                     simulated_time_basis=method))
    entry = pd.DataFrame(entry_errors,columns=['trajectory','approach','observed_t','sim_t','error_s','simulated_time_basis'])
    overlaps = []
    for lane,rows in starts.groupby('actual_lane'):
        if lane not in net[0]:
            continue
        shape = net[0][lane][1]
        along = shape[-1]-shape[0]
        projection = rows[['actual_x','actual_y']].to_numpy() @ (along/np.linalg.norm(along))
        order = np.argsort(-projection)
        for lead,follow in zip(order,order[1:]):
            gap_m = projection[lead]-projection[follow]-rows.iloc[lead].actual_length_m
            if gap_m<0:
                overlaps.append(dict(lane=lane,leader=rows.iloc[lead].trajectory,follower=rows.iloc[follow].trajectory,
                                     gap_m=float(gap_m)))
    safety = safe_audit(run,checks)
    safety['completed_id_count'] = len(set(safety['completed_ids'])&ids)
    completed_ids = safety.pop('completed_ids')
    coverage = pairs.paired_samples.sum()/max(pairs.shared_scope_observed_samples.sum(),1)
    full_coverage = pairs.paired_samples.sum()/max(pairs.scoped_observed_samples.sum(),1)
    exit_cov = pairs.exit_error_s.notna().mean()
    identity_cover = len(identity & set(audit.trajectory) & ids)/len(ids)
    first_frame = set(frames['simulated'].loc[frames['simulated'].tick.eq(0),'trajectory'])
    expected_initial = set(cohort.loc[cohort.input_source.eq('initial_snapshot'),'trajectory'])
    failures = {stage:[] for stage in STAGES}
    def fail(stage, condition, description):
        if condition:
            failures[STAGES[stage-1]].append(description)
    max_gap = float(peak_gap.excess_m) if peak_gap is not None else None
    fail(1,route_cov<gates['min_route_coverage'] or broken,'Disconnected route or missing observed movement')
    fail(1,any(x['max_offset_m'] is None or x['max_offset_m']>gates['max_stopbar_offset_m']
               for x in bars.values()),'Stop-line geometry outside frozen reference tolerance')
    fail(1,gap_duration>=gates['min_gar_gap_excess_duration_s'],'Sustained GAR internal net-gap excess above threshold')
    if strict_network_gates:
        fail(1,extended_network['lane_level_static_reachability']['lane_reachability_rate']!=1.0,
             'Extended network gate: lane reachability is incomplete or unverified')
        lane_counts = extended_network['approach_lane_count_match']
        fail(1,lane_counts['match_rate']!=1.0 or lane_counts['checked_sections']!=lane_counts['total_sections'],
             'Extended network gate: lane counts differ from the reference or are unverified')
        continuity = extended_network['internal_connection_continuity']
        fail(1,not continuity['checked_connections'],
             'Extended network gate: no internal connections have comparable queue evidence')
        fail(1,bool(continuity['exceeded_via_ids']),
             'Extended network gate: sustained internal queue gap at '+', '.join(continuity['exceeded_via_ids']))
    fail(2,identity_cover<gates['min_identity_coverage'] or set(routes)!=ids or
         set(audit.trajectory)!=ids or audit.trajectory.duplicated().any() or first_frame!=expected_initial,
         'Vehicle identity, route, input audit or first-frame cohort mismatch')
    fail(2,len(overlaps)>gates['max_initial_overlaps'],'Initial bumper overlap')
    fail(2,any(hashes[name]!=value for name,value in observation_hashes.items()),'Run cohort or observation differs from frozen input')
    fail(3,not signal_ok or conflict>gates['max_protected_conflict_ticks'],'Invalid signal log or simultaneous protected conflict')
    if strict_signal_gates:
        for detail in signal_failures(extended_signal):
            fail(3,True,'Extended signal gate: '+detail)
    fail(4,safety['collisions']>0 or not safety['collision_check_effective'],'Collision or missing collision audit')
    fail(4,safety['teleports']>0 or (gates['require_teleport_audit'] and not safety['teleport_check_effective']),
         'Teleport or missing teleport audit')
    fail(4,safety['completed']!=len(ids) or set(completed_ids)!=ids or len(completed_ids)!=len(ids) or
         safety['unfinished_ids']!=[] or set(tracks['simulated'])!=ids,'Unfinished or missing simulation vehicles')
    fail(4,coverage<gates['min_observed_sample_coverage'] or exit_cov<gates['min_exit_coverage'],
         'Trajectory or expected exit coverage below threshold')
    fail(4,eligible==0 or valid_travel/max(eligible,1)<gates['min_objective_travel_pair_coverage'] or
         any(not event or event[2] not in lanes for data in passages.values() for event in data.values()),
         'Required travel or lane-level discharge samples missing')
    if strict_demand_gates:
        for gate_row in demand['gates']:
            fail(gate_row['stage'],gate_row['status'] in ('FAIL','UNVERIFIED'),
                 f"Extended demand gate: {gate_row['metric']} {gate_row['status']} "
                 f"({gate_row['value']!r}, required {gate_row['operator']} {gate_row['bound']})")
    events = []
    if peak_gap is not None:
        events.append(dict(id='gar_queue_gap',type='internal_queue_gap',stage=STAGES[0],t_s=peak_gap.tick*step,
                           roi=[-36,-1,*cfg['gap_range_y_m']],lane=cfg['gap_lane'],
                           vehicles=list(dict.fromkeys([peak_gap.front_id_sim,peak_gap.trajectory_sim,
                                                       peak_gap.front_id_obs,peak_gap.trajectory_obs])),
                           net_gap_excess_m=max_gap,head_spacing_observed_m=peak_gap.head_spacing_m_obs,
                           head_spacing_simulated_m=peak_gap.head_spacing_m_sim,
                           observed_net_gap_m=peak_gap.net_gap_m_obs,simulated_net_gap_m=peak_gap.net_gap_m_sim))
    far = pairs[pairs.group.eq('N_to_E')&pairs.exit_error_s.abs().ge(cfg['cross_cycle_s'])]
    if len(far):
        car = far.loc[far.exit_error_s.abs().idxmax()]
        crossing_event = passages['observed' if car.exit_error_s>0 else 'simulated'][car.trajectory]
        if crossing_event:
            events.append(dict(id='north_cross_cycle',type='cross_cycle',stage=STAGES[4],t_s=crossing_event[0],
                               roi=[-39,9,132,242],lane=car.observed_near_lane,vehicles=[car.trajectory],
                               signed_exit_error_s=car.exit_error_s))
    peak_q = queue.loc[queue.error.abs().idxmax()]
    queued = frames['simulated'].loc[frames['simulated'].tick.eq(round(peak_q.time_s/step)) &
                                     frames['simulated'].lane.eq(peak_q.lane) &
                                     frames['simulated'].y.between(*rules['queue']['north_range_y_m']) &
                                     frames['simulated'].speed.lt(rules['queue']['stopped_speed_m_s'])]
    events.append(dict(id='north_peak_queue',type='queue_discrepancy',stage=STAGES[4],t_s=peak_q.time_s,
                       roi=[-36,1,140,241],lane=int(peak_q.lane),vehicles=queued.trajectory.head(4).tolist(),
                       signed_queue_error_veh=int(peak_q.error)))
    events = events[:cfg['top_k']]
    context = []
    if len(anchor):
        row = anchor.iloc[0]
        context = [dict(id='garage_same_clock',type='garage_same_clock',stage=STAGES[0],
                        t_s=cfg['garage_evidence_time_s'],roi=[-36,-1,*cfg['gap_range_y_m']],
                        lane=cfg['gap_lane'],vehicles=list(dict.fromkeys(
                            [row.front_id_sim,row.trajectory_sim,row.front_id_obs,row.trajectory_obs])),
                        head_spacing_observed_m=row.head_spacing_m_obs,head_spacing_simulated_m=row.head_spacing_m_sim)]
    for event in events+context:
        event['requested_t_s'] = event['t_s']
        event['t_s'] = round(round(event['t_s']/step)*step,9)
        event['observed_unix_ms'] = rules['observation']['origin_unix_ms']+round(event['t_s']*1000)
        event['frame_offsets_s'] = cfg['frame_offsets_s']
        event['candidate_lamp_state'] = signals.state.iloc[round(event['t_s']/step)] if signal_ok and (
            round(event['t_s']/step)<len(signals)) else None
    peaks = {label:{str(k):int(v) for k,v in queue.groupby('lane')[label].max().items()}
             for label in ('observed','simulated')}
    peak_ratio = {s:d['11']/d['12'] if d['12'] else None for s,d in peaks.items()}
    stage_metrics = [
        dict(route_coverage=route_cov,disconnected_pairs=broken,stopline_offsets=bars,
             extended_metrics=extended_network,
             lane_residual_rows=len(residuals),parallel_queue_columns={s:int((queue.groupby('time_s')[s]
                                                                           .apply(lambda a:(a>0).sum())).max())
                                                                       for s in ('observed','simulated')},
             gar_paired_samples=len(gap),max_internal_queue_gap_m={
                 'observed':gap.net_gap_m_obs.max(),'simulated':gap.net_gap_m_sim.max()},max_gar_gap_excess_m=max_gap,
             longest_gar_gap_excess_s=gap_duration,
             garage_evidence_time_s=cfg['garage_evidence_time_s'],
             garage_evidence_cross_connection_spacing_m={s:float(anchor[f'head_spacing_m_{s}'].iloc[0])
                                                          if len(anchor) else None for s in ('obs','sim')},
             gar_connections=[c for c in net[2] if c['from']=='N_left_entry' and c['to']=='N_mid'
                              and 'N_mid_'+c['toLane'] in rules['queue']['simulated_lane_codes']]),
        dict(identity_turn_coverage=identity_cover,initial_lane_match_rate=starts.actual_lane.eq(starts.lane_hint_id).mean(),
             extended_metrics=demand_input,
             initial_lane_evidence='observed-derived lane hint vs actual placement',initial_overlaps=overlaps,
             boundary_entry_error=ex.summarize_errors(entry.loc[entry.simulated_time_basis.eq('interpolated_crossing'),'error_s']),
             boundary_input_proxy_error=ex.summarize_errors(entry.loc[entry.simulated_time_basis.eq('first_inserted_inside_boundary'),'error_s']),
             boundary_entry_expected=int(cohort.input_source.eq('boundary_crossing').sum()),
             insertion_delay_p95_s=delays.quantile(.95),insertion_delay_max_s=delays.max()),
        dict(evidence_source='trajectory_inference',direct_observed_lamp_states=None,
             extended_metrics=extended_signal,
             protected_conflict_ticks=conflict,cycle_rows=len(cyc),suspected_red_counts={
                 s:{k:sum(r['source']==s and r['category']==k for r in red) for k in ('non_right','RTOR')}
                 for s in frames},red_event_basis='candidate-state at physical stop section; tolerance and turn class applied'),
        dict(**safety,completion_rate=safety['completed_id_count']/len(ids),expected_exit_coverage=exit_cov,
             extended_metrics=demand_safety,
             trajectory_sample_coverage=coverage,full_observed_lifecycle_coverage=full_coverage,
             unpaired_by_lifecycle=unpaired.groupby('lifecycle').sample_count.sum().to_dict()),
        dict(objectives=values,travel_by_group=travel_diag,exit_mae_s=float(pairs.exit_error_s.abs().mean()),
             extended_metrics=behavior,
             groups=groups,sequence_inversions=ordering,near_stop_lane_match=near,cross_cycle_by_observed_lane=cross_cycles,
             queue_lane_peak=peaks,queue_peak_ratio_11_12=peak_ratio),
        dict(status='measured' if rules['observation']['role']=='independent_holdout' else 'pending',
             reason='Requires paired verification on the independent observation dataset',
             dataset_role=rules['observation']['role'],independent_observation_error=None),
    ]
    artifacts = dict(queue_timeseries=queue,discharge_timeseries=discharge,vehicle_pairs=pairs,cycle_metrics=cyc,
                     unpaired_vehicles=unpaired,lane_residuals=residuals,garage_gaps=gap,
                     red_suspects=pd.DataFrame(red,columns=['source','movement','trajectory','t_s','category']),
                     boundary_entries=entry,keyframe_samples=snapshots(frames,events+context,cohort,step,cfg['frame_offsets_s']))
    artifacts['map_segments'] = pd.DataFrame(
        [(lane,*a,*b) for lane,(_,shape) in sorted(net[0].items()) if not lane.startswith(':')
         for a,b in zip(shape,shape[1:])],columns=['lane','x1','y1','x2','y2'])
    if sha(protocol_path)!=digest or any(sha(run/k)!=v for k,v in hashes.items()) or any(
            sha(obs_dir/k)!=v for k,v in observation_hashes.items()):
        raise ValueError('Evaluation inputs changed during read-only measurement')
    output.mkdir(parents=True,exist_ok=False)
    entries, supplemental = {}, {}
    for name,table in {**artifacts, **behavior_tables}.items():
        if table.empty and not len(table.columns):
            table = pd.DataFrame(columns=['movement','lane','cycle','count_obs','count_sim'])
        path = output/f'{name}.csv'
        table.to_csv(path,index=False,float_format='%.9f')
        index = supplemental if name in behavior_tables else entries
        index[name] = dict(path=path.name,sha256=sha(path),rows=len(table))
    if supplemental:
        behavior['artifacts'] = supplemental
    decision = verdict(failures,values,rules)
    if rules['observation']['role']=='independent_holdout':
        stage_metrics[5]['independent_observation_error'] = decision['total_score']
    summary = json_values(dict(
        meta=dict(protocol_sha256=digest,protocol_id=rules['id'],input_sha256=hashes,
                  observation_sha256=observation_hashes,observation=rules['observation'],run=str(run),
                  seed=checks.get('seed'),artifacts=entries,verification=rules['verification'],
                  stoplines=cfg['stoplines'],truncation=rules['truncation']),
        verdict=decision,objective=dict(valid=decision['objective_valid'],rules=rules['objectives']),
        stages={name:dict(metrics,hard_gate_passed=not failures[name] if i<4 else None)
                for i,(name,metrics) in enumerate(zip(STAGES,stage_metrics))},
        anomaly_events=events,context_events=context))
    dump(output/'eval_summary.json',summary)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--protocol',type=Path,default=PROTOCOL)
    parser.add_argument('--network-ref',type=Path,default=DEFAULT_REFERENCE)
    parser.add_argument('--strict-network-gates',action='store_true')
    parser.add_argument('--signal-ref',type=Path,default=DEFAULT_SIGNAL_REFERENCE)
    parser.add_argument('--strict-signal-gates',action='store_true')
    parser.add_argument('--demand-ref',type=Path,default=DEFAULT_DEMAND_REFERENCE)
    parser.add_argument('--strict-demand-gates',action='store_true')
    parser.add_argument('--behavior-ref',type=Path,default=DEFAULT_BEHAVIOR_REFERENCE)
    args = parser.parse_args()
    summary = evaluate_run(args.run,args.output,args.protocol,network_ref=args.network_ref,
                           strict_network_gates=args.strict_network_gates,signal_ref=args.signal_ref,
                           strict_signal_gates=args.strict_signal_gates,demand_ref=args.demand_ref,
                           strict_demand_gates=args.strict_demand_gates,behavior_ref=args.behavior_ref)
    print(json.dumps(summary['verdict'],ensure_ascii=False))


if __name__=='__main__':
    main()
