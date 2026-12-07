"""Demand/initialization audit and run validity, independent of the frozen score.

obs_data accepts a mapping with standard trajectories (trajectory, t, x, y,
speed), an observed cohort, and optional input_states. sim_outputs can also
provide input_audit, tripinfo_path, log_path, collision_path and runner checks.
Positions are vehicle fronts and time is elapsed simulation seconds on both sides.
"""

import argparse
from collections import Counter
from functools import lru_cache
import hashlib
from io import BytesIO
from itertools import combinations
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from src.calibration.evaluation.demand_safety import safety_evidence, trip_records
from src.calibration.evaluation.evaluate import crossing, sha
from src.calibration.evaluation.network_metrics import Network, load_reference
from src.calibration.j2_evaluator import gate

ROOT = Path(__file__).resolve().parents[3]
DEFAULT_REFERENCE = ROOT/'configs/calibration/j2_demand_reference.json'
SIDES = ('observed', 'simulated')
INITIAL, FULL = 'initial_at_window_start', 'full_entry_crossing'
AFTER_STOP, AFTER_ENTRY = 'first_seen_after_stopline', 'first_seen_after_entry'
UNKNOWN, ABSENT = 'unresolved_visible_entry', 'not_seen_in_window'
THRESHOLDS = dict(max_initial_overlaps=0, min_initial_lane_match_rate=.95, max_insertion_delay_p95_s=1.,
                  max_uninserted_vehicles=0, max_collisions=0, max_teleports=0,
                  max_vehicle_length_bias_m=.3, max_entry_speed_mae_mps=1.,
                  min_completion_rate=1., min_expected_exit_match_rate=1.)


def records(frame):
    if frame is None or frame.empty:
        return {}
    if frame.trajectory.duplicated().any():
        raise ValueError('Duplicate vehicle identifiers in an input ledger')
    return frame.set_index('trajectory').to_dict('index')


def number(value):
    try:
        x = float(value)
    except (TypeError, ValueError):
        return None
    return x if np.isfinite(x) else None


def stats(values):
    values = list(values)
    return dict(n=len(values), mean_s=float(np.mean(values)) if values else None,
                p95_s=float(np.quantile(values, .95)) if values else None,
                max_s=max(values) if values else None)


def route_requests(path, config, inputs):
    root = ET.parse(path).getroot()
    routes = {r.attrib['id']:r.get('edges', '').split() for r in root.findall('route')}
    types = {v.attrib['id']:v.attrib for v in root.findall('vType')}
    requests = {}
    for row in root.findall('vehicle') + root.findall('trip'):
        attrs = row.attrib
        inline = row.find('route')
        edges = inline.get('edges', '').split() if inline is not None else routes.get(row.get('route'), [])
        if row.tag == 'trip':
            edges = [edge for edge in (row.get('from'), *row.get('via', '').split(), row.get('to')) if edge]
        if attrs['id'] in requests:
            raise ValueError('Duplicate vehicle ID in route file')
        requests[attrs['id']] = dict(edges=edges, attrs=attrs, type=types.get(row.get('type'), {}))
    # Route-only files used by TraCI carry registered templates; input_states holds the request clock.
    prefix, type_prefix = config.get('route_id_prefix'), config.get('type_id_prefix')
    if prefix and not root.findall('vehicle') and not root.findall('trip'):
        for key, edges in routes.items():
            if key.startswith(prefix):
                ident = key.removeprefix(prefix)
                kind = types.get(type_prefix+ident, {}) if type_prefix is not None else {}
                requests[ident] = dict(edges=edges, attrs={}, type=kind)
    return requests, len(root.findall('flow'))


def directions(request, config):
    edges = request.get('edges', ())
    incoming = {e:k for k, group in config.get('approach_edges', {}).items() for e in group}
    outgoing = {e:k for k, group in config.get('exit_edges', {}).items() for e in group}
    for index, edge in enumerate(edges):
        if edge in incoming:
            return incoming[edge], next((outgoing[e] for e in edges[index+1:] if e in outgoing), None)
    return None, None


def identity_audit(cohort, requests, config, flows, network, inputs):
    ids, supplied = set(cohort), set(requests)
    mismatch, unknown, disconnected = [], [], []
    connections = {(link['from'], link['to']) for _, _, link in network.connections}
    for ident, request in sorted(requests.items()):
        edges = request['edges']
        pairs = [(a,b) for a,b in zip(edges, edges[1:]) if (a,b) not in connections]
        bad = [e for e in edges if e not in network.edges]
        if pairs or bad:
            disconnected.append(dict(trajectory=ident, disconnected_pairs=pairs, unknown_edges=bad))
        if ident not in cohort:
            continue
        side, end = directions(request, config)
        expected = cohort[ident].get('approach'), cohort[ident].get('exit_side')
        if None in (side, end) or None in expected:
            unknown.append(ident)
        elif (side, end) != expected:
            mismatch.append(dict(trajectory=ident, expected=expected, actual=(side,end)))
    missing = sorted(ids-supplied)
    return dict(expected=len(ids), supplied=len(supplied), id_coverage=len(ids&supplied)/len(ids) if ids else None,
                turn_coverage=(len(ids)-len(missing)-len(mismatch)-len(unknown))/len(ids)
                if ids and config.get('approach_edges') and config.get('exit_edges') else None,
                missing_ids=missing, unexpected_ids=sorted(supplied-ids), mismatched_turns=mismatch,
                unverified_turn_ids=unknown, disconnected_routes=disconnected,
                missing_request_state_ids=sorted(supplied-inputs.keys()) if inputs else None,
                unexpected_request_state_ids=sorted(inputs.keys()-supplied), unresolved_flow_definitions=flows)


def track_groups(frame):
    return {} if frame is None else {i:g.sort_values('t') for i,g in frame.groupby('trajectory')}


def cross(track, section, start, limit, gap):
    if track is None or section is None:
        return None
    at = crossing(track, gate(section), start=start, max_gap=gap)
    if at is None or at > limit:
        return None
    return float(at), float(np.interp(at, track.t, track.speed))


def past_stop(row, spec):
    if not spec:
        return False
    a, b = np.asarray(spec['line'], dtype=float)
    delta = b-a
    norm = np.array([-delta[1], delta[0]])
    norm *= 1 if norm @ spec['travel_direction'] > 0 else -1
    return float((np.array([row.x,row.y])-a) @ norm) > 1e-7


def classify(track, section, stop, start, end, gap, tolerance, warm_candidate=True):
    row = dict(category=ABSENT, event_time_s=None, crossing_speed_mps=None, first_visible_s=None)
    if track is None:
        return row
    inside = track[(track.t >= start-tolerance) & (track.t < end)]
    if inside.empty:
        return row
    first = inside.iloc[0]
    row['first_visible_s'] = float(first.t)
    if warm_candidate and abs(first.t-start) <= tolerance:
        return dict(row, category=INITIAL, event_time_s=start)
    event = cross(track, section, start, end, gap)
    after_entry = section and section[2]*(first[section[0]]-section[1]) >= -1e-7
    if event and event[0] < end and (not after_entry or event[0] <= first.t+tolerance):
        return dict(row, category=FULL, event_time_s=event[0], crossing_speed_mps=event[1])
    if past_stop(first, stop):
        category = AFTER_STOP
    elif after_entry:
        category = AFTER_ENTRY
    else:
        category = UNKNOWN
    return dict(row, category=category, event_time_s=float(first.t))


def arrival_metrics(classifications, timing, width):
    start, end = timing
    bins = max(1, int(np.ceil((end-start)/width)))
    counts = {s:Counter() for s in classifications}
    admissions = {s:Counter() for s in classifications}
    groups = set()
    for side, rows in classifications.items():
        for row in rows:
            groups.add((row['approach'], row['exit_side']))
            if row['event_time_s'] is None or row['category'] == INITIAL:
                continue
            slot = min(bins-1,int((row['event_time_s']-start)//width))
            key = row['approach'], row['exit_side'], slot
            if row['category'] == FULL:
                counts[side][key] += 1
            admissions[side][key] += 1
    def summarize(approach, end_side, matching):
        rows = []
        for i in range(bins):
            counts_at = {s:sum(counts[s][a,b,i] for a,b in matching) if s in counts else None for s in SIDES}
            a,b = (counts_at[s] for s in SIDES)
            rows.append(dict(start_s=start+i*width, end_s=min(end,start+(i+1)*width), **counts_at,
                             absolute_difference=abs(b-a) if None not in (a,b) else None,
                             visible_or_crossing={s:sum(admissions[s][a,b,i] for a,b in matching)
                                                  if s in admissions else None for s in SIDES}))
        totals = {s:sum(r[s] for r in rows) if s in counts else None for s in SIDES}
        obs,sim = (totals[s] for s in SIDES)
        return dict(approach=approach, exit_side=end_side, **totals,
                    absolute_difference=abs(sim-obs) if None not in (obs,sim) else None,
                    max_bin_difference=max(r['absolute_difference'] for r in rows) if sim is not None else None,
                    visible_or_crossing={s:sum(r['visible_or_crossing'][s] for r in rows)
                                         if s in admissions else None for s in SIDES}, bins=rows)
    ordered = sorted(groups)
    return dict(evidence_source='interpolated_directed_entry_crossings', bin_s=width, window_s=[start,end],
                total=summarize(None,None,ordered),
                by_approach=[summarize(a,None,[(p,q) for p,q in ordered if a==p]) for a in sorted({p for p,_ in ordered})],
                by_movement=[summarize(a,b,[(a,b)]) for a,b in ordered])


def common_checkpoint_audit(specs, tracks, cohort, eligible, start, limit, max_gap, *, include_speed_samples=False):
    """Measure both sides at registered visible checkpoints, separately from source entries."""
    rows = []
    for approach, spec in sorted(specs.items()):
        section = spec['section']
        vehicles = sorted(i for i in eligible if cohort[i].get('approach') == approach)
        source_events = {s:{i:cross(group.get(i),section,start,limit,max_gap) for i in vehicles}
                         for s,group in tracks.items()}
        obs = source_events['observed']
        sim = source_events.get('simulated',{})
        comparisons = [dict(trajectory=i, observed_time_s=obs[i][0], simulated_time_s=sim[i][0],
                            time_error_s=sim[i][0]-obs[i][0], speed_error_mps=sim[i][1]-obs[i][1])
                       for i in vehicles if obs[i] and sim.get(i)]
        if include_speed_samples:
            for row in comparisons:
                i = row['trajectory']
                row.update(observed_speed_mps=obs[i][1],simulated_speed_mps=sim[i][1])
        def errors(field):
            samples = [r[field] for r in comparisons]
            return dict(mae=float(np.abs(samples).mean()),bias=float(np.mean(samples))) if samples else None
        rows.append(dict(approach=approach,section=section,interpretation=spec.get('interpretation'),
                         expected=len(vehicles),observed=sum(bool(v) for v in obs.values()),
                         simulated=sum(bool(v) for v in sim.values()) if 'simulated' in tracks else None,
                         paired=len(comparisons) if 'simulated' in tracks else None,
                         time_error_s=errors('time_error_s'),speed_error_mps=errors('speed_error_mps'),
                         details=comparisons))
    return dict(status='measured' if specs else 'unverified_missing_checkpoint_reference',
                start_s=start,horizon_s=limit,by_approach=rows,
                paired_total=sum(r['paired'] for r in rows) if specs and 'simulated' in tracks else None,
                expected_total=sum(r['expected'] for r in rows))


def point_on(shape, station):
    segment = np.diff(shape,axis=0)
    distance = np.r_[0,np.linalg.norm(segment,axis=1).cumsum()]
    return np.array([np.interp(station,distance,shape[:,axis]) for axis in range(2)])


def projection(xy, shape):
    delta = np.diff(shape,axis=0)
    length = np.linalg.norm(delta,axis=1)
    good = length > 1e-9
    if not good.any():
        return None, None
    unit = delta[good]/length[good,None]
    offsets = xy-shape[:-1][good]
    dist = ((offsets*unit).sum(axis=1)).clip(0,length[good])
    i = int(np.argmin(np.linalg.norm(offsets-unit*dist[:,None],axis=1)))
    return float(np.r_[0,length.cumsum()][:-1][good][i]+dist[i]),unit[i]


def native_lane(row):
    value = row.get('native_lane',row.get('lane'))
    return None if pd.isna(value) else value


def body(point, unit, length, width):
    lateral = np.array([-unit[1],unit[0]])*width/2
    back = point-unit*length
    return np.array([point-lateral,point+lateral,back+lateral,back-lateral])


def rectangle_penetration(a, b):
    depths = []
    for box in (a,b):
        for axis in np.diff(box[:3],axis=0):
            axis = axis/np.linalg.norm(axis)
            p,q = a@axis,b@axis
            depths.append(float(min(p.max(),q.max())-max(p.min(),q.min())))
    return min(depths)


def initial_audit(network, expected, requests, inputs, observed, simulated, audit, start, tolerance):
    def snapshot(tracks, ident):
        track = tracks.get(ident)
        if track is None:
            return None
        rows = track[(track.t-start).abs() <= tolerance]
        return rows.iloc[0] if len(rows) else None
    detail, footprints, unavailable = [], [], []
    initial_requests = {i for i,r in inputs.items() if r.get('kind') == 'initial'}
    if not inputs:
        initial_requests = {i for i,r in requests.items() if number(r['attrs'].get('depart')) == start}
    actual_ids = ({i for i in simulated if snapshot(simulated,i) is not None} if simulated is not None
                  else initial_requests)
    for ident in sorted(set(expected)|actual_ids):
        request = requests.get(ident,dict(edges=[],attrs={},type={}))
        hint, attrs, kind = inputs.get(ident,{}), request['attrs'], request['type']
        runtime = audit.get(ident,{})
        original = snapshot(observed,ident)
        placed = snapshot(simulated,ident) if simulated is not None else None
        lane_hint = hint.get('lane_hint_id')
        if lane_hint not in network.lanes and original is not None:
            lane_hint = native_lane(original)
        routed_lane = attrs.get('departLane')
        if routed_lane not in network.lanes and str(routed_lane).isdigit() and request['edges']:
            routed_lane = network.edges.get(request['edges'][0],{}).get(int(routed_lane))
        lane = native_lane(placed) if placed is not None else hint.get('lane_hint_id',routed_lane)
        li = network.lanes.get(lane)
        length = number(runtime.get('actual_length_m',kind.get('length',hint.get('length_m'))))
        width = number(runtime.get('actual_width_m',kind.get('width',hint.get('width_m'))))
        point = None
        if placed is not None:
            point = np.array([placed.x,placed.y])
        elif simulated is None and ident in initial_requests and li is not None:
            station = number(hint.get('requested_lane_position_m'))
            if station is None:
                station = number(attrs.get('departPos'))
            if station is not None:
                shape = li[1]
                if station < 0:
                    station += np.linalg.norm(np.diff(shape,axis=0),axis=1).sum()
                point = point_on(shape,station)
            elif None not in (number(hint.get('x')),number(hint.get('y'))):
                point = np.array([hint['x'],hint['y']],dtype=float)
        if li is None or point is None or length is None or length <= 0:
            unavailable.append(ident)
            continue
        s, unit = projection(point,li[1])
        if unit is None:
            unavailable.append(ident)
            continue
        angle = number(placed.get('heading')) if placed is not None else None
        if angle is None and simulated is None and number(hint.get('angle_deg')) is not None:
            angle = np.deg2rad(90.-float(hint['angle_deg']))
        body_heading = np.array([np.cos(angle),np.sin(angle)]) if angle is not None else unit
        rectangles = body(point,body_heading,length,width) if width is not None and width > 0 else None
        footprints.append((ident,lane,s,length,rectangles))
        lane_match = bool(lane_hint==lane) if lane_hint in network.lanes else None
        original_station = projection(np.array([original.x,original.y]),li[1])[0] if original is not None and lane_match else None
        detail.append(dict(trajectory=ident, expected_lane=lane_hint if lane_hint in network.lanes else None,
                           actual_lane=lane, lane_matched=lane_match,
                           observed_to_placement_distance_m=float(np.linalg.norm(point-[original.x,original.y]))
                           if original is not None else None,
                           longitudinal_offset_m=s-original_station if original_station is not None else None))
    overlaps = []
    for a,b in combinations(footprints,2):
        leader,follower = sorted((a,b),key=lambda r:r[2],reverse=True)
        gap = leader[2]-leader[3]-follower[2] if a[1]==b[1] else None
        if a[4] is not None and b[4] is not None:
            depth = rectangle_penetration(a[4],b[4])
        else:
            depth = -gap if gap is not None else None
        if depth is not None and depth > 1e-8:
            overlaps.append(dict(vehicle_ids=[a[0],b[0]],lanes=[a[1],b[1]],same_lane_bumper_gap_m=gap,
                                 estimated_penetration_m=depth,geometry_basis='oriented_footprint' if
                                 a[4] is not None and b[4] is not None else 'same_lane_bumper_interval'))
    errors = [abs(r['longitudinal_offset_m']) for r in detail if r['longitudinal_offset_m'] is not None]
    matched = sum(r['lane_matched'] is True for r in detail)
    compared = sum(r['lane_matched'] is not None for r in detail)
    return dict(evidence_source='actual_initial_fcd' if simulated is not None else 'planned_initial_placement',
                expected_count=len(expected), actual_or_planned_count=len(actual_ids),
                missing_ids=sorted(set(expected)-actual_ids), extra_ids=sorted(actual_ids-set(expected)),
                unverified_vehicles=unavailable, initial_overlaps=len(overlaps) if footprints or not expected else None,
                overlap_details=overlaps, initial_lane_match_rate=matched/compared if compared else None,
                lane_matches=matched,lane_compared=compared, longitudinal_sample_count=len(errors),
                mae_m=float(np.mean(errors)) if errors else None, p95_m=float(np.quantile(errors,.95)) if errors else None,
                details=detail)


def entry_and_window(rows, expected, tracks, exit_events, start, end, gap, tolerance, entry_sections):
    categories = Counter(r['category'] for r in rows)
    visible = len(rows)-categories[ABSENT]
    full, initial = categories[FULL], categories[INITIAL]
    new = visible-initial
    censored = [r['trajectory'] for r in rows if r['category'] != ABSENT and
                (exit_events.get(r['trajectory']) is None or exit_events[r['trajectory']][0] >= end)]
    present_at_end = [i for i in censored if tracks[i].t.min() <= end+tolerance and
                      tracks[i].t.max() >= end-tolerance and (tracks[i].t-end).abs().min() <= gap]
    coverage = dict(status='measured' if new and entry_sections else 'unverified_no_eligible_section_samples',
                    complete_crossings=full if entry_sections else None, new_visible_sample_count=new,
                    coverage_rate=full/new if new and entry_sections else None,
                    by_category={k:categories[k] for k in (INITIAL,FULL,AFTER_ENTRY,AFTER_STOP,UNKNOWN,ABSENT)},
                    details=rows)
    window = dict(start_s=start,end_s=end,in_scope_vehicle_count=visible,
                  expected_cohort_visible_count=sum(r['trajectory'] in expected and r['category'] != ABSENT for r in rows),
                  warm_start_count=initial,new_visible_count=new,unique_verified_line_entries=full,
                  left_truncated_initial_count=initial,right_censored_or_exit_unverified_count=len(censored),
                  right_censored_or_exit_unverified_ids=censored,observed_at_window_end_without_verified_exit_count=len(present_at_end),
                  window_end_present_ids=present_at_end)
    return coverage,window


def insertions(expected, initial_ids, requests, inputs, audit, trips, sim_tracks, observed_entries, threshold):
    rows, missing, unverified = [], [], []
    for ident in sorted(expected):
        hint, run, trip = inputs.get(ident,{}), audit.get(ident,{}), trips.get(ident,{})
        requested = number(hint.get('input_time_s'))
        if requested is None:
            requested = number(requests.get(ident,{}).get('attrs',{}).get('depart'))
        actual, source = number(run.get('actual_input_time_s')), 'runtime_insertion_audit'
        if actual is None:
            actual, source = number(trip.get('depart')), 'sumo_trip_depart'
        if actual is None or actual < 0:
            track = sim_tracks.get(ident)
            actual, source = (float(track.t.iloc[0]), 'first_fcd_sample_proxy') if track is not None else (None,None)
        if actual is None:
            missing.append(ident)
        if ident in initial_ids:
            continue
        obs = observed_entries.get(ident,{})
        crossing_t = obs.get('event_time_s') if obs.get('category') == FULL else None
        delay = actual-requested if None not in (actual,requested) else None
        if delay is None or source == 'first_fcd_sample_proxy':
            unverified.append(ident)
        rows.append(dict(trajectory=ident,requested_time_s=requested,actual_insertion_time_s=actual,time_basis=source,
                         raw_request_offset_s=delay,delay_s=max(delay,0.) if delay is not None else None,
                         observed_complete_crossing_s=crossing_t,
                         offset_vs_observed_crossing_s=actual-crossing_t if None not in (actual,crossing_t) else None))
    measured = [r for r in rows if r['delay_s'] is not None and r['time_basis'] != 'first_fcd_sample_proxy']
    return dict(**stats(r['delay_s'] for r in measured),
                uninserted_count=len(missing),uninserted_ids=missing,details=rows,
                unverified_or_proxy_timing_ids=unverified,
                early_insertion_ids=[r['trajectory'] for r in measured if r['raw_request_offset_s'] < -1e-6],
                over_threshold=[r for r in measured if r['delay_s'] > threshold+1e-8])


def composition(expected, initial_ids, cohort, requests, inputs, audit, trips, entries, dynamic):
    classes = {side:Counter() for side in SIDES}
    lengths = {side:[] for side in SIDES}
    speeds, station_speeds, lengths_paired = [],[],[]
    for ident in sorted(expected):
        car, request = cohort.get(ident,{}), requests.get(ident,{})
        kind, hint = request.get('type',{}),inputs.get(ident,{})
        measured, trip = audit.get(ident,{}),trips.get(ident,{})
        obs_class = car.get('sumo_vclass',car.get('vehicle_class'))
        sim_class = measured.get('actual_vehicle_class',kind.get('vClass'))
        obs_length = number(car.get('length_m'))
        sim_length = number(measured.get('actual_length_m',kind.get('length')))
        if pd.notna(obs_class):
            classes['observed'][obs_class] += 1
        if pd.notna(sim_class):
            classes['simulated'][sim_class] += 1
        if obs_length is not None:
            lengths['observed'].append(obs_length)
        if sim_length is not None:
            lengths['simulated'].append(sim_length)
        if None not in (obs_length,sim_length):
            lengths_paired.append(sim_length-obs_length)
        if ident in initial_ids:
            continue
        a = number(hint.get('speed_m_s'))
        event_a = entries['observed'].get(ident,{})
        event_b = entries.get('simulated',{}).get(ident,{})
        station_a,station_b = event_a.get('crossing_speed_mps'),event_b.get('crossing_speed_mps')
        if a is None:
            a = station_a
        b = number(measured.get('actual_speed_m_s',trip.get('departSpeed')))
        if None not in (a,b) and dynamic:
            speeds.append(dict(trajectory=ident,observed_mps=a,simulated_mps=b,error_mps=b-a,
                               observed_basis='registered_input_state' if number(hint.get('speed_m_s')) is not None
                               else 'observed_full_crossing'))
        if None not in (station_a,station_b):
            station_speeds.append(station_b-station_a)
    def summarized(side):
        counts = classes[side]
        sample = lengths[side]
        return dict(class_counts=dict(counts), class_shares={k:v/counts.total() for k,v in sorted(counts.items())},
                    class_sample_count=counts.total(), length_sample_count=len(sample),
                    length_mean_m=float(np.mean(sample)) if sample else None,
                    length_p95_m=float(np.quantile(sample,.95)) if sample else None)
    a,b = (summarized(s) for s in SIDES)
    def diff(key):
        return b[key]-a[key] if None not in (a[key],b[key]) else None
    def speed_summary(values):
        return dict(n=len(values),mae_mps=float(np.abs(values).mean()) if values else None,
                    bias_mps=float(np.mean(values)) if values else None)
    entry = speed_summary([s['error_mps'] for s in speeds])
    return dict(observed=a,simulated=b,simulated_length_basis='runtime_audit_or_declared_vehicle_type',
                length_bias_m=float(np.mean(lengths_paired)) if lengths_paired else None,
                length_pair_count=len(lengths_paired),length_mean_difference_m=diff('length_mean_m'),
                length_p95_bias_m=diff('length_p95_m'),entry_speed_sample_count=entry['n'],
                entry_speed_mae_mps=entry['mae_mps'],entry_speed_bias_mps=entry['bias_mps'],
                entry_speed_evidence='requested_observed_input_snapshot_vs_actual_admission_speed',
                same_section_crossing_speed=speed_summary(station_speeds),entry_speed_details=speeds)


def completion(expected, sim_tracks, exit_events, trips, has_tripinfo, safety, horizon):
    teleported = {i for r in safety['teleport_events'] for i in r['vehicle_ids']}
    exited, matched, issues = [],[],[]
    for ident in sorted(expected):
        trip = trips.get(ident,{})
        t = number(trip.get('arrival'))
        terminal = t is not None and 0 <= t <= horizon and trip.get('vaporized') in (None,'','false','0')
        flags = []
        if ident not in sim_tracks:
            flags.append('uninserted_or_missing_trajectory')
        if ident in teleported:
            flags.append('teleported')
        if exit_events.get(ident) is None:
            flags.append('expected_exit_crossing_missing')
        if not terminal:
            flags.append('trip_not_normally_completed_by_horizon' if has_tripinfo else 'trip_records_unavailable')
        if not any(f in flags for f in ('expected_exit_crossing_missing','teleported','uninserted_or_missing_trajectory')):
            matched.append(ident)
        if flags:
            track = sim_tracks.get(ident)
            issues.append(dict(trajectory=ident,reasons=flags,route_arrival_s=t,
                               last_sample_s=float(track.t.iloc[-1]) if track is not None else None))
        else:
            exited.append(ident)
    trustworthy = bool(expected) and safety['teleport_identity_complete'] and safety['teleports'] is not None
    return dict(status='measured' if trustworthy and has_tripinfo else 'unverified_incomplete_safety_or_trip_evidence',
                horizon_s=horizon,expected_count=len(expected),normal_completed_count=len(exited) if trustworthy and has_tripinfo else None,
                completed_ids=exited if trustworthy and has_tripinfo else None,
                completion_rate=len(exited)/len(expected) if trustworthy and has_tripinfo else None,
                expected_exit_match_rate=len(matched)/len(expected) if trustworthy else None,
                raw_expected_exit_crossings=sum(exit_events.get(i) is not None for i in expected),
                abnormal_or_unfinished=issues)


def corridor_audit(network, requests, inputs, config):
    controls = {r['tl'] for _,_,r in network.connections if r.get('tl')}
    boundaries = set(config.get('corridor_internal_entry_edges', []))
    if len(controls) <= 1 and not boundaries and len(config.get('intersections', [])) <= 1:
        return {'applicable':False}
    injected = []
    for ident, request in requests.items():
        state = inputs.get(ident,{})
        edges = request['edges']
        entry = state.get('edge_hint') or (edges[0] if edges else None)
        if entry in boundaries and state.get('kind') != 'initial':
            injected.append(dict(trajectory=ident,internal_entry_edge=entry))
    return dict(applicable=True,status='injected_internal_demand' if injected else
                'no_registered_internal_injections' if boundaries else 'unverified_missing_boundary_reference',
                checked_internal_edges=sorted(boundaries),injected_vehicles=injected,
                provenance='declared_route_origins_and_explicit_input_edge_hints')


def audit_window(config):
    timing = list(map(float,config.get('arrival_window_s',[0.,300.])))
    end = float(config.get('completion_horizon_s',timing[1]))
    width = float(config.get('arrival_bin_s',60))
    if len(timing) != 2 or not np.isfinite([*timing,end,width]).all() or timing[0] >= timing[1] or end < timing[1] or width <= 0:
        raise ValueError('Demand clock needs an ordered arrival window, positive bin width, and a following completion horizon')
    return timing,end,width


def section_geometry(network, sections, path_edges):
    result = {}
    for label, spec in sections.items():
        axis, coordinate, direction, low, high = spec
        if axis not in ('x','y') or direction not in (-1,1) or low >= high or not np.isfinite([coordinate,low,high]).all():
            raise ValueError(f'Malformed section {label}: {spec}')
        u = 0 if axis == 'x' else 1
        candidates = []
        for lane, (edge,shape,_) in network.lanes.items():
            if edge not in path_edges.get(label,set()):
                continue
            a,b = shape[:-1],shape[1:]
            step = b[:,u]-a[:,u]
            mask = (direction*step > 0) & ((a[:,u]-coordinate)*(b[:,u]-coordinate) <= 0)
            if mask.any():
                lateral = a[mask,1-u]+(coordinate-a[mask,u])/step[mask]*(b[mask,1-u]-a[mask,1-u])
                if ((lateral >= low) & (lateral <= high)).any():
                    candidates.append(lane)
        result[label] = dict(status='model_lane_crossing_found' if candidates else 'unverified_no_matching_route_lane',
                             candidate_lane_ids=sorted(candidates))
    return result


def audit_boundary_geometry(network, requests, config):
    entering, exiting, turns = {},{},{}
    for request in requests.values():
        a,b = directions(request,config)
        edges = request['edges']
        sources = config.get('approach_edges',{}).get(a,[])
        targets = config.get('exit_edges',{}).get(b,[])
        if a is not None:
            split = next((i for i,e in enumerate(edges) if e in sources),None)
            entering.setdefault(a,set()).update(edges[:split+1] if split is not None else [])
        if b is not None:
            split = next((i for i,e in enumerate(edges) if e in targets),None)
            downstream = edges[split:] if split is not None else []
            exiting.setdefault(b,set()).update(downstream)
            turns.setdefault(f'{a}->{b}',set()).update(downstream)
    return dict(entries=section_geometry(network,config.get('entry_sections',{}),entering),
                exits=section_geometry(network,config.get('exit_sections',{}),exiting),
                movement_exits=section_geometry(network,config.get('movement_exit_sections',{}),turns))


def threshold_checks(layer1, layer2, thresholds):
    first = layer1['initial_state_audit']
    insert = layer1['insertion_delay_and_uninserted']
    comp = layer1['vehicle_composition_and_entry_speed']
    done, safe = layer2['vehicle_completion_rate'],layer2['collisions_and_teleports']
    identity = layer1['identity_and_turn_audit']
    checks = []
    def check(stage, name, value, bound, minimum=False, applicable=True):
        status = ('NOT_APPLICABLE' if not applicable else 'UNVERIFIED' if value is None else
                  'PASS' if ((value+1e-8 >= bound) if minimum else (value <= bound+1e-8)) else 'FAIL')
        checks.append(dict(stage=stage,metric=name,value=value,bound=bound,operator='>=' if minimum else '<=',status=status))
    for stage, key, value, name, minimum in (
        (2,'initial_overlaps',first['initial_overlaps'],'max_initial_overlaps',False),
        (2,'initial_lane_match_rate',first['initial_lane_match_rate'],'min_initial_lane_match_rate',True),
        (2,'insertion_delay_p95_s',insert.get('p95_s'),'max_insertion_delay_p95_s',False),
        (2,'uninserted_vehicles',insert.get('uninserted_count'),'max_uninserted_vehicles',False),
        (2,'length_bias_abs_m',abs(comp['length_bias_m']) if comp['length_bias_m'] is not None else None,'max_vehicle_length_bias_m',False),
        (2,'entry_speed_mae_mps',comp['entry_speed_mae_mps'],'max_entry_speed_mae_mps',False),
        (4,'completion_rate',done.get('completion_rate'),'min_completion_rate',True),
        (4,'expected_exit_match_rate',done.get('expected_exit_match_rate'),'min_expected_exit_match_rate',True),
        (4,'collisions',safe.get('collisions'),'max_collisions',False),
        (4,'teleports',safe.get('teleports'),'max_teleports',False)):
        applies = not (key == 'initial_lane_match_rate' and not (first['expected_count'] or first['actual_or_planned_count']))
        if key in ('insertion_delay_p95_s','entry_speed_mae_mps') and 'details' in insert and not insert['details']:
            applies = False
        check(stage,key,value,thresholds[name],minimum,applies)
    for key in ('id_coverage','turn_coverage'):
        check(2,key,identity[key],1.,True)
    for name in ('missing_ids','extra_ids','unverified_vehicles'):
        check(2,'initial_'+name,len(first[name]),0)
    for name in ('unexpected_ids','disconnected_routes','unexpected_request_state_ids'):
        check(2,name,len(identity[name]),0)
    check(2,'unresolved_flow_definitions',identity['unresolved_flow_definitions'],0)
    if 'unverified_or_proxy_timing_ids' in insert:
        check(2,'unverified_insertion_timing',len(insert['unverified_or_proxy_timing_ids']),0)
    for name in ('collision_check_effective','teleport_check_effective'):
        evidence = safe.get(name)
        check(4,name,int(evidence) if evidence is not None else None,1,True)
    return checks


def evaluate_demand_and_validity(net_path, route_path, obs_data, sim_outputs=None, reference_config=None):
    config, reference = load_reference(reference_config)
    thresholds = THRESHOLDS | config.get('thresholds',{})
    window,horizon,width = audit_window(config)
    start,end = window
    gap = config.get('max_crossing_sample_gap_s',.100001)
    tolerance = config.get('snapshot_tolerance_s',1e-6)
    network = Network(net_path)
    inputs = records(obs_data.get('input_states'))
    cohort = records(obs_data.get('cohort'))
    requests, flows = route_requests(route_path,config,inputs)
    expected = {ident for ident, car in cohort.items() if (time:=number(car.get('entry_time_s'))) is None or
                start <= time < end or car.get('input_source') == 'initial_snapshot' or
                car.get(config.get('initial_flag_field','initial_at_window_start')) is True}
    dynamic = sim_outputs is not None
    run = sim_outputs or {}
    audit = records(run.get('input_audit'))
    trips = trip_records(run.get('tripinfo_path'))
    observed = track_groups(obs_data.get('trajectories'))
    simulated = track_groups(run.get('trajectories')) if dynamic else None
    all_tracks = {'observed':observed}
    if dynamic:
        all_tracks['simulated'] = simulated
    entries,exits,cover,scopes = {},{},{},{}
    geometry = dict(entry_sections=config.get('entry_sections',{}),exit_sections=config.get('exit_sections',{}),
                    movement_exit_sections=config.get('movement_exit_sections',{}),
                    stoplines=config.get('stoplines',{}),window_s=window,completion_horizon_s=horizon,
                    evidence_source=config.get('section_evidence','unverified_missing_reference'),
                    observation_trajectory_evidence=obs_data.get('trajectory_evidence','provided_trajectory_samples'))
    geometry['network_geometry_audit'] = audit_boundary_geometry(network,requests,config)
    for side,tracks in all_tracks.items():
        rows, exit_events = [],{}
        ids = expected if side == 'observed' else expected | (set(tracks)-set(cohort))
        for ident in sorted(ids):
            a,b = directions(requests.get(ident,{}),config)
            car = cohort.get(ident,{})
            if side == 'observed' or a is None or b is None:
                a,b = car.get('approach',a),car.get('exit_side',b)
            approach,target = a or 'unmapped',b or 'unmapped'
            track = tracks.get(ident)
            source = car.get('input_source')
            warm = side == 'simulated' or not isinstance(source,str) or source == 'initial_snapshot'
            result = classify(track,geometry['entry_sections'].get(approach),geometry['stoplines'].get(approach),
                              start,end,gap,tolerance,warm)
            rows.append(dict(trajectory=ident,approach=approach,exit_side=target,**result))
            # Completion always uses the registered expected observation target for a cohort vehicle.
            expected_a,expected_b = car.get('approach',approach),car.get('exit_side',target)
            section = geometry['movement_exit_sections'].get(f'{expected_a}->{expected_b}',
                                                              geometry['exit_sections'].get(expected_b))
            exit_events[ident] = cross(track,section,start,horizon,gap)
        entries[side],exits[side] = rows,exit_events
        cover[side],scopes[side] = entry_and_window(rows,expected,tracks,exit_events,start,end,gap,tolerance,
                                                   geometry['entry_sections'])
    by_id = {s:{r['trajectory']:r for r in rows} for s,rows in entries.items()}
    initial_ids = {r['trajectory'] for r in entries['observed'] if r['category'] == INITIAL}
    initial_ids |= {i for i in expected if cohort[i].get('input_source')=='initial_snapshot'}
    matched_crossings = (sum(by_id['simulated'][i]['category']==FULL for i,r in by_id['observed'].items()
                             if r['category']==FULL) if dynamic and geometry['entry_sections'] else None)
    a,b = scopes['observed'],scopes.get('simulated')
    pending = {'status':'not_evaluated_static_only'}
    layer1 = dict(geometry_and_window_reference=geometry,
                  identity_and_turn_audit=identity_audit(cohort,requests,config,flows,network,inputs),
                  approach_turn_arrival_counts=arrival_metrics(entries,window,width) if geometry['entry_sections'] else
                  dict(status='unverified_missing_entry_sections',total=None,by_approach=[],by_movement=[]),
                  entry_section_full_crossing_coverage=dict(**cover,paired_complete_crossings=matched_crossings,
                      simulated_coverage_of_observed_full_crossings=matched_crossings/cover['observed']['complete_crossings']
                      if matched_crossings is not None and cover['observed']['complete_crossings'] else None),
                  common_checkpoint_crossings=common_checkpoint_audit(config.get('common_checkpoints',{}),all_tracks,
                      cohort,expected-initial_ids,start,horizon,gap),
                  insertion_delay_and_uninserted=insertions(expected,initial_ids,requests,inputs,audit,trips,simulated,
                      by_id['observed'],thresholds['max_insertion_delay_p95_s']) if dynamic else pending,
                  window_vehicle_count_alignment=dict(**scopes,expected_cohort_count=len(expected),
                      registered_request_ids_outside_window=sorted(set(cohort)-expected),
                      differences={k:b[k]-a[k] for k in ('in_scope_vehicle_count','warm_start_count','new_visible_count',
                          'right_censored_or_exit_unverified_count')} if b is not None else None),
                  initial_state_audit=initial_audit(network,initial_ids,requests,inputs,observed,simulated,audit,start,tolerance),
                  vehicle_composition_and_entry_speed=composition(expected,initial_ids,cohort,requests,inputs,audit,trips,by_id,dynamic),
                  corridor_internal_boundary_audit=corridor_audit(network,requests,inputs,config))
    safety = safety_evidence(run) if dynamic else pending
    layer2 = dict(collisions_and_teleports=safety,
                  vehicle_completion_rate=completion(expected,simulated,exits['simulated'],trips,
                      run.get('tripinfo_path') is not None,safety,horizon) if dynamic else pending)
    gate_rows = threshold_checks(layer1,layer2,thresholds)
    return dict(reference=reference,static_only=not dynamic,thresholds=thresholds,gates=gate_rows,
                transport_input_consistency=layer1,run_validity=layer2)


@lru_cache(maxsize=2)
def raw_observation(path, transform_path, raw_stamp, transform_stamp, origin, frame_step, frame_origin, id_pairs):
    transform = json.loads(transform_path.read_text('utf-8'))
    id_map = dict(id_pairs)
    columns = ['vehicle_id','frame_id','global_time','global_x','global_y','v_vel','lane_id']
    parts = []
    for chunk in pd.read_csv(path,usecols=columns,chunksize=100_000):
        keep = chunk.vehicle_id.isin(id_map) & chunk.global_time.sub(chunk.frame_id*frame_step).eq(frame_origin)
        parts.append(chunk.loc[keep])
    frame = pd.concat(parts, ignore_index=True)
    if frame.empty:
        raise ValueError('Configured raw observation and recording clock contain no cohort trajectories')
    xy = (frame[['global_x','global_y']].to_numpy()-transform['global_origin_ft']) @ np.asarray(
        transform['matrix']) + transform['sumo_offset_m']
    frame = frame.assign(trajectory=frame.vehicle_id.map(id_map),t=(frame.global_time-origin)/1000,
                         x=xy[:,0],y=xy[:,1],speed=frame.v_vel*.3048,lane=frame.lane_id)
    if frame.duplicated(['trajectory','t']).any():
        raise ValueError('Duplicate raw trajectory frames within registered recording')
    return frame,dict(source='registered_raw_recording',file=str(path),sha256=sha(path),
                      transform_file=str(transform_path),transform_sha256=sha(transform_path))


def read_observation(folder, config, clipped=None, cohort=None, origin=None, dataset_id=None):
    folder = Path(folder)
    registered = config.get('raw_observation')
    origin = config.get('observation_origin_unix_ms') if origin is None else origin
    if registered and dataset_id in (None,registered.get('dataset_id')) and cohort is not None and 'vehicle_id' in cohort:
        raw,tf = (ROOT/registered[field] for field in ('path','coordinate_transform'))
        if raw.is_file() and tf.is_file() and origin is not None:
            id_pairs = tuple(sorted(zip(cohort.vehicle_id,cohort.trajectory)))
            return raw_observation(raw,tf,raw.stat().st_mtime_ns,tf.stat().st_mtime_ns,origin,
                                   registered['frame_step_ms'],registered['frame_clock_origin_unix_ms'],id_pairs)
    full_name = config.get('observed_full_trajectory_file')
    path = folder/full_name if full_name else None
    if path is not None and path.is_file():
        raw = path.read_bytes()
        frame = pd.read_csv(BytesIO(raw))
        meta = dict(source='archived_observation_export_may_be_clipped_at_entry_or_exit',file=str(path.resolve()),
                    sha256=hashlib.sha256(raw).hexdigest())
    else:
        if clipped is not None:
            return clipped,dict(source='clipped_observation_trajectories',full_file_available=False)
        path = folder/'post_entry_observed_trajectories.csv'
        frame = pd.read_csv(path)
        meta = dict(source='clipped_observation_trajectories',file=str(path.resolve()),sha256=sha(path))
    if 't' not in frame:
        if origin is None:
            raise ValueError('Register observation_origin_unix_ms when using raw global timestamps')
        frame['t'] = (frame.global_time-origin)/1000
    if 'speed' not in frame:
        frame['speed'] = frame.v_vel*.3048
    if 'lane_id' in frame and 'lane' not in frame:
        frame['lane'] = frame.lane_id
    return frame,meta


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--net',type=Path,required=True)
    parser.add_argument('--route',type=Path,required=True)
    parser.add_argument('--obs',type=Path,required=True,help='Observation directory containing complete_cohort.csv')
    parser.add_argument('--inputs',type=Path,help='Optional planned input_states.csv')
    parser.add_argument('--ref',type=Path,default=DEFAULT_REFERENCE)
    args = parser.parse_args()
    cfg,_ = load_reference(args.ref)
    cohort = pd.read_csv(args.obs/'complete_cohort.csv')
    frame,evidence = read_observation(args.obs,cfg,cohort=cohort)
    path = args.inputs or args.route.with_name('input_states.csv')
    result = evaluate_demand_and_validity(args.net,args.route,dict(trajectories=frame,trajectory_evidence=evidence,
        cohort=cohort,input_states=pd.read_csv(path) if path.is_file() else None),
        reference_config=args.ref)
    print(json.dumps(result,ensure_ascii=False,allow_nan=False))


if __name__ == '__main__':
    main()
