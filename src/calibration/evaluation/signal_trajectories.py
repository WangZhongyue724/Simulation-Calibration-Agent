"""Shared crossing extraction and dynamic signal statistics for both trajectory sources."""

from bisect import bisect_right
from collections import defaultdict

import numpy as np

from src.calibration.evaluation.signal_metrics import GREEN, OPEN, SIDES, aggregate_cycles, gate_cycle, rule_matches


class Timeline:
    def __init__(self, rows):
        self.rows = list(rows)
        self.starts = [r[0] for r in self.rows]
        if any(a >= b for a, b in zip(self.starts, self.starts[1:])):
            raise ValueError('Signal intervals must be ordered')

    def state(self, time):
        i = bisect_right(self.starts, time+1e-8)-1
        return self.rows[i][2] if i >= 0 and time < self.rows[i][1]-1e-8 else ''

    def windows(self, index_set, horizon):
        result = []
        previous_open = False
        for a, b, state in self.rows:
            if a >= horizon:
                break
            lamps = {state[i] for i in index_set if i < len(state)}
            green, opened = bool(lamps & GREEN), bool(lamps & OPEN)
            if green and (not previous_open or not result):
                result.append(dict(start_s=a, green_end_s=b, clearance_end_s=b))
            elif result and opened and previous_open:
                result[-1]['clearance_end_s'] = b
            if result and green:
                result[-1]['green_end_s'] = b
            previous_open = opened
        return result


def timeline_for(rows, program, horizon, log=None, scheduled=None):
    if log is not None and len(log):
        records = []
        prev_t = None
        for row in log.itertuples():
            time, state = float(row.time_s), row.state
            if prev_t is not None and time <= prev_t:
                raise ValueError('Signal state log times must be increasing')
            if not records or state != records[-1][1]:
                records.append((time, state))
            step = time-prev_t if prev_t is not None else 0.
            prev_t = time
        return Timeline((a, records[i+1][0] if i+1<len(records) else prev_t+step, state)
                        for i, (a, state) in enumerate(records))
    if scheduled is not None and len(scheduled):
        return Timeline((float(row.start_s), float(row.end_s), row.state) for row in scheduled.itertuples())
    period = rows[-1][1]
    phase_at_zero = float(program.get('offset', 0)) % period
    expanded = []
    shift = -phase_at_zero
    while shift < horizon:
        expanded.extend((max(0., a+shift), b+shift, state) for a, b, state in rows if b+shift > 1e-9)
        shift += period
    return Timeline(expanded)


def geometry(net, links, config):
    edges = {e.attrib['id']: e for e in net.findall('edge')}
    lanes = {(name, lane.attrib['index']): lane for name, edge in edges.items() for lane in edge.findall('lane')}
    junctions = {j.attrib['id']: j for j in net.findall('junction')}
    parents = {key: edges[key].get('to') for key in edges}
    result = defaultdict(list)
    for link in links:
        key = (link['from'], link['to'])
        lane = lanes.get((key[0], link['fromLane']))
        if lane is None or not lane.get('shape') or not (link.get('linkIndex') or '').isdigit():
            continue
        shape = points(lane.get('shape'))
        center = shape[-1]
        vector = shape[-1]-shape[-2]
        if not np.linalg.norm(vector):
            continue
        direction = vector/np.linalg.norm(vector)
        line = config.get('stop_lines', {}).get(key[0])
        if line:
            a, b = np.asarray(line, dtype=float)
            tangent = (b-a)/np.linalg.norm(b-a)
            normal = np.array([-tangent[1], tangent[0]])
            direction = normal if normal @ direction > 0 else -normal
            center = center - ((center-a)@direction)*direction
        result[key].append(dict(index=int(link['linkIndex']), center=center, direction=direction,
                                native_lane=lane.attrib['id'], edge=key[0], width=float(lane.get('width', 3.2)),
                                parent=parents[key[0]], via=link.get('via'), link=link,
                                rtor=link.get('dir') == 'r' and any(rule_matches(rule, link)
                                                                  for rule in config.get('rtor_rules', []))))
    return result, junctions


def points(shape):
    return np.asarray([[float(x) for x in p.split(',')[:2]] for p in shape.split()])


def extract_vehicle(ident, track, options, horizon, max_gap_s):
    time = track.t.to_numpy()
    xy = track[['x', 'y']].to_numpy()
    lane = track.native_lane.to_numpy() if 'native_lane' in track else None
    speed = track.speed.to_numpy()
    candidates = []
    projections = []
    for link in options:
        offset = xy-link['center']
        longitudinal = offset@link['direction']
        lateral = offset@np.array([-link['direction'][1], link['direction'][0]])
        projections.append((longitudinal, np.abs(lateral) <= link['width']/2+.35))
        hits = np.flatnonzero((longitudinal[:-1] <= 0) & (longitudinal[1:] > 0) &
                              (np.diff(time) > 0) & (np.diff(time) <= max_gap_s))
        for i in hits:
            f = -longitudinal[i]/(longitudinal[i+1]-longitudinal[i])
            t = float(time[i]+f*(time[i+1]-time[i]))
            distance = abs(lateral[i]+f*(lateral[i+1]-lateral[i]))
            if not 0 <= t < horizon or distance > link['width']/2+.35:
                continue
            native = lane is not None and (link['via'] in lane[max(0,i-1):i+4] or
                                           lane[i] == link['native_lane'])
            candidates.append((distance, t, link, native))
            break
    sample = dict(t=time, speed=speed, upstream=np.any(
        [inside & (distance >= -20) & (distance <= 0) for distance, inside in projections], axis=0))
    if not candidates:
        return None, sample
    direct = [r for r in candidates if r[3]]
    selected = direct or candidates
    minimum = min(r[0] for r in selected)
    near = [r for r in selected if r[0]-minimum <= .05]
    _, t, _, _ = min(near, key=lambda r: (r[0], r[1], r[2]['index']))
    return dict(trajectory=ident, t_s=t, indexes=sorted({r[2]['index'] for r in near}),
                right_turn=all(r[2]['link'].get('dir') == 'r' for r in near),
                rtor_allowed=all(r[2]['rtor'] for r in near)), sample


def lamp_for(event, timeline):
    state = timeline.state(event['t_s'])
    lamps = {state[i] for i in event['indexes'] if i < len(state)}
    if lamps and lamps <= GREEN:
        return 'green'
    if lamps and lamps <= set('yY'):
        return 'yellow'
    if lamps and lamps <= set('rRs'):
        return 'red'
    if lamps and lamps <= OPEN:
        return 'green_or_yellow'
    return 'unknown'


def queued(sample, t, before, after):
    left, right = np.searchsorted(sample['t'], [t-before-1e-8, t+after+1e-8])
    return bool(np.any(sample['upstream'][left:right] & (sample['speed'][left:right] < 1.)))


def assess_samples(hits, tail_hits, samples, window, limit, previous_time):
    start, end = window['start_s'], window['clearance_end_s']
    first, last = hits[0] if hits else None, tail_hits[-1] if tail_hits else None
    first_t, last_t = (e['t_s'] if e else None for e in (first, last))
    initial_queue = start > previous_time+1e-8 and any(queued(s, start, .3, 0) for s in samples.values())
    observed_hits = {e['trajectory'] for e in hits}
    cut_by_red = end + .3 < limit and any(queued(s, end, 0, .3) for ident, s in samples.items()
                                        if ident not in observed_hits)
    first_valid = first is not None and (initial_queue or start-2 <= first_t <= start+8)
    end_censored = end + .3 >= limit
    last_valid = last is not None and not end_censored and (cut_by_red or end-5 <= last_t <= end)
    first_start = None
    if first_valid and start > previous_time+1e-8 and queued(samples[first['trajectory']], start, .3, 0):
        sample = samples[first['trajectory']]
        times = sample['t'][(sample['t'] >= start) & (sample['t'] <= first_t) & (sample['speed'] >= 1.)]
        if len(times):
            first_start = float(times[0])
    return dict(first_cross_s=first_t, last_cross_s=last_t, first_start_s=first_start,
                first_vehicle=first['trajectory'] if first else None, last_vehicle=last['trajectory'] if last else None,
                crossing_count=len(hits), initial_queue=initial_queue, cut_by_red=cut_by_red,
                onset_eligible=first_valid, end_eligible=last_valid, end_censored=end_censored,
                onset_reason=None if first_valid else 'no_initial_queue',
                end_reason=None if last_valid else 'window_censored' if end_censored else 'undersaturated_early_clear')


def release_cycles(key, options, timelines, events, samples, limit):
    planned = timelines['observed'].windows({o['index'] for o in options}, limit)
    rows = []
    for i, window in enumerate(planned):
        start, end = window['start_s'], window['clearance_end_s']
        lower = max(planned[i-1]['clearance_end_s'], start-2) if i else 0.
        upper = min(limit, max(end, planned[i+1]['start_s']-2) if i+1 < len(planned) else limit)
        cohorts = {side: [e for e in events[side] if lower <= e['t_s'] < upper and not e['rtor']]
                   for side in SIDES}
        valid = {side: [e for e in cohorts[side] if e['t_s'] < end and
                        e['lamp'] in ('green', 'yellow', 'green_or_yellow')] for side in SIDES}
        # A narrowly early departure is also evidence for onset bias. It never
        # counts as green-window coverage or as a valid green-tail departure.
        sync = {side: [e for e in cohorts[side] if start-2 <= e['t_s'] < start]+valid[side] for side in SIDES}
        sides = {side: assess_samples(sync[side], valid[side], samples[side], window, limit,
                                      timelines[side].starts[0]) for side in SIDES}
        for side in SIDES:
            sides[side]['crossing_count'] = len(cohorts[side])
        rates = {side: coverage(cohorts[side]) for side in SIDES}
        rows.append(gate_cycle(dict(movement=key, cycle=i+1, **window, window_rates=rates), sides))
    return rows


def coverage(events):
    eligible = [e for e in events if not e['rtor'] and e['lamp'] != 'unknown']
    covered = sum(e['lamp'] != 'red' for e in eligible)
    return dict(coverage_rate=covered/len(eligible) if eligible else None, eligible=len(eligible),
                covered=covered, excluded_rtor=sum(e['rtor'] for e in events),
                unknown=sum(e['lamp'] == 'unknown' for e in events))


def red_audit(events):
    red = [e for e in events if e['lamp'] == 'red']
    non_right = [e for e in red if not e['right_turn']]
    rtor = [e for e in red if e['right_turn']]
    permitted = [e for e in red if e['rtor']]
    unauthorized = [e for e in red if e['right_turn'] and not e['rtor']]
    return dict(status='measured' if events else 'unverified_no_crossings',
                non_right_red_entries=len(non_right), rtor_entries=len(rtor),
                permitted_rtor_entries=len(permitted),
                unauthorized_right_red_entries=len(unauthorized),
                red_entry_details=red, non_right_red_entry_details=non_right,
                rtor_entry_details=rtor, permitted_rtor_entry_details=permitted,
                unauthorized_right_red_entry_details=unauthorized,
                unknown_lamp_crossings=sum(e['lamp'] == 'unknown' for e in events),
                total_crossings=len(events))


def inside_polygon(xy, polygon):
    x, y = xy.T
    inside = np.zeros(len(xy), dtype=bool)
    for (ax, ay), (bx, by) in zip(polygon, np.roll(polygon, 1, axis=0)):
        if ay != by:
            inside ^= ((ay > y) != (by > y)) & (x < (bx-ax)*(y-ay)/(by-ay)+ax)
    return inside


def internal_clearance(net, options, junctions, frames, timelines, limit, tolerance):
    nodes = {o['parent'] for group in options.values() for o in group}
    registered = [junctions[n] for n in nodes if n in junctions]
    lanes = {lane for j in registered for lane in j.get('intLanes', '').split()}
    lanes.update(o['via'] for group in options.values() for o in group if o['via'])
    # Cover chained internal lanes, including internal waiting positions.
    queue = [e for e in net.findall('edge') if e.get('function') == 'internal']
    owners = {e.attrib['id']: {l.attrib['id'] for l in e.findall('lane')} for e in queue}
    while True:
        downstream = {c.attrib['via'] for c in net.findall('connection') if c.get('via') and
                      owners.get(c.get('from'), set()) & lanes}
        if downstream <= lanes:
            break
        lanes |= downstream
    polygons = [points(j.attrib['shape']) for j in registered if j.get('shape')]
    summary = {}
    for side in SIDES:
        rows = []
        frame = frames[side]
        native = side == 'simulated' and 'native_lane' in frame and bool(lanes)
        basis = 'internal_simulation_lanes' if native else 'junction_polygon_front_position_proxy'
        polygon_frame = (frame[np.any([inside_polygon(frame[['x','y']].to_numpy(), p) for p in polygons], axis=0)]
                         if polygons else None)
        occupied = frame[frame.native_lane.isin(lanes)] if native else polygon_frame
        intervals = timelines[side].rows
        start = None
        previous = ''
        for a, _, state in intervals:
            is_red = bool(state) and set(state) <= set('rR')
            if is_red and start is None:
                start = a
            if not is_red and start is not None:
                if start > 0 and a < limit and any(lamp in 'yY' for lamp in previous):
                    # previous records the aspect immediately before the all-red interval.
                    ids = occupancy_at(occupied, a, tolerance)
                    proxy = occupancy_at(polygon_frame, a, tolerance)
                    rows.append(dict(start_s=start, end_s=a, count=len(ids) if ids is not None else None,
                                     vehicle_ids=ids, polygon_proxy_count=len(proxy) if proxy is not None else None))
                start = None
            if not is_red:
                previous = state
        measurable = occupied is not None and bool(rows)
        summary[side] = dict(status='measured' if measurable else
                                     'unverified_missing_internal_geometry' if occupied is None else
                                     'unverified_no_all_red_interval',
                             evidence_source=basis if occupied is not None else 'unverified_missing_internal_geometry',
                             all_red_residual_vehicles=sum(r['count'] for r in rows) if measurable else None,
                             max_residual_vehicles=max(r['count'] for r in rows) if measurable else None,
                             polygon_proxy_residual_vehicles=sum(r['polygon_proxy_count'] for r in rows)
                             if rows and polygon_frame is not None else None,
                             all_red_intervals=rows)
    return summary


def occupancy_at(frame, time, tolerance):
    return sorted(frame.loc[(frame.t-time).abs() <= tolerance+1e-8, 'trajectory'].unique()) if frame is not None else None


def dynamic_checks(net, tls, links, rows, program, config, obs_data, sim_outputs):
    frames = dict(observed=obs_data['trajectories'], simulated=sim_outputs['trajectories'])
    routes = {side: data.get('routes', obs_data.get('routes', {})) for side, data in
              zip(SIDES, (obs_data, sim_outputs))}
    tracks = {s: {i: g.sort_values('t') for i, g in frame.groupby('trajectory')} for s, frame in frames.items()}
    if any(f.empty for f in frames.values()):
        return {name: {'status': 'unverified_empty_trajectories'} for name in
                ('phase_onset_sync_offset', 'red_light_entry_audit',
                 'yellow_and_all_red_clearance_alignment', 'cycle_green_discharge_window_match')}
    limit = min(config.get('analysis_horizon_s', float('inf')), *(float(f.t.max()) for f in frames.values()))
    options, junctions = geometry(net, links, config)
    scheduled = sim_outputs.get('candidate_timeline')
    actual = sim_outputs.get('signals')
    if isinstance(actual, dict):
        actual = actual.get(tls)
    if isinstance(scheduled, dict):
        scheduled = scheduled.get(tls)
    timelines = dict(observed=timeline_for(rows, program, limit, scheduled=scheduled),
                     simulated=timeline_for(rows, program, limit, log=actual, scheduled=scheduled))
    limit = min(limit, *(t.rows[-1][1] for t in timelines.values()))
    cycles, all_events, timeline_rows = [], {s: [] for s in SIDES}, []
    simulated_timeline_rows = []
    missing_routes = {side: 0 for side in SIDES}

    def aspect_rows(timeline, indices, key):
        output = []
        for a, b, state in timeline.rows:
            if a >= limit:
                break
            lamps = {state[i] for i in indices if i < len(state)}
            aspect = ('green' if lamps & GREEN else 'yellow' if lamps & set('yY') else
                      'red' if lamps <= set('rRs') and lamps else 'unknown')
            if output and output[-1]['aspect'] == aspect:
                output[-1]['end_s'] = min(b, limit)
            else:
                output.append(dict(movement=key, start_s=a, end_s=min(b, limit), aspect=aspect))
        return output

    for movement, group in options.items():
        key = config.get('movement_labels', {}).get('->'.join(movement), ' → '.join(movement))
        found, samples = {}, {}
        for side in SIDES:
            found[side], samples[side] = [], {}
            for ident, track in tracks[side].items():
                route = routes[side].get(ident, ())
                if not any(pair == movement for pair in zip(route, route[1:])):
                    continue
                event, samples[side][ident] = extract_vehicle(ident, track, group, limit,
                                                             config.get('max_crossing_sample_gap_s', .5))
                if event:
                    event.update(movement=key, lamp=lamp_for(event, timelines[side]))
                    event['rtor'] = event['lamp'] == 'red' and event['rtor_allowed']
                    found[side].append(event)
            found[side].sort(key=lambda e: (e['t_s'], e['trajectory']))
            all_events[side].extend(found[side])
        cycles.extend(release_cycles(key, group, timelines, found, samples, limit))
        indices = sorted({o['index'] for o in group})
        timeline_rows.extend(aspect_rows(timelines['observed'], indices, key))
        simulated_timeline_rows.extend(aspect_rows(timelines['simulated'], indices, key))
    for side in SIDES:
        missing_routes[side] = len(tracks[side].keys() - routes[side].keys())
    evidence = dict(observed=config.get('plan', {}).get('evidence_source', 'unverified_missing_reference'),
                    simulated='simulated_signal_state_log' if actual is not None and len(actual) else 'loaded_program_proxy',
                    uncertainty=config.get('plan', {}).get('uncertainty'))
    clears = internal_clearance(net, options, junctions, frames, timelines, limit,
                                config.get('clearance_sample_tolerance_s', .051))
    for side in SIDES:
        clears[side]['yellow_crossings'] = sum(e['lamp'] == 'yellow' for e in all_events[side])
        clears[side]['ambiguous_green_yellow_crossings'] = sum(e['lamp'] == 'green_or_yellow' for e in all_events[side])
    def delta(metric):
        a, b = (clears[s][metric] for s in SIDES)
        return b-a if a is not None and b is not None else None
    threshold = config.get('discharge_window_coverage_threshold', .95)
    rate_rows = [dict(movement=row['movement'], cycle=row['cycle'], start_s=row['start_s'], **row['window_rates'])
                 for row in cycles]
    return dict(phase_onset_sync_offset=dict(**aggregate_cycles(cycles), evidence=evidence),
                red_light_entry_audit=dict(**{s: red_audit(all_events[s]) for s in SIDES},
                                           status='measured', evidence=evidence,
                                           evidence_sources={'observed': evidence['observed'],
                                                             'simulated': evidence['simulated']},
                                           missing_route_count=missing_routes,
                                           crossings=all_events),
                yellow_and_all_red_clearance_alignment=dict(**clears, evidence=evidence,
                    status='measured' if all(clears[s]['status'] == 'measured' for s in SIDES)
                           else 'partially_unverified',
                    yellow_crossing_difference=delta('yellow_crossings'),
                    all_red_residual_difference=delta('all_red_residual_vehicles')),
                cycle_green_discharge_window_match=dict(**{s: coverage(all_events[s]) for s in SIDES},
                    status='measured', evidence=evidence, threshold=threshold,
                    cycle_unit='movement_cycle_window', cycles=rate_rows,
                    anomalous_cycles=[dict(movement=row['movement'], cycle=row['cycle'], start_s=row['start_s'],
                        sides=[s for s in SIDES if row[s]['coverage_rate'] is not None and row[s]['coverage_rate'] < threshold])
                        for row in rate_rows if any(row[s]['coverage_rate'] is not None and
                                                   row[s]['coverage_rate'] < threshold for s in SIDES)]),
                phase_timeline=timeline_rows, phase_timeline_simulated=simulated_timeline_rows,
                analysis_horizon_s=limit)
