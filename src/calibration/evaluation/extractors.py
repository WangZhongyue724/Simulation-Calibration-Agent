"""Symmetric point, crossing, queue and signal features for the J2 evaluator."""
from itertools import combinations
import math
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from src.calibration.j2_evaluator import gate, read_simulation, region_queue, sample_crossing, trajectory_groups


def read_observed(path, origin):
    df = pd.read_csv(path).rename(columns={'lane_id': 'lane'})
    return df.assign(t=(df.global_time-origin)/1000, speed=df.v_vel*.3048)[
        ['trajectory', 't', 'x', 'y', 'speed', 'lane', 'heading']]


def standard_frame(frame, lane_codes, step):
    """Use the same grid and preserve both native and common lane identifiers."""
    result = frame.copy()
    result['native_lane'] = result.lane
    result['lane'] = result.lane.map(lane_codes) if lane_codes is not None else result.lane
    result['tick'] = np.rint(result.t/step).astype(int)
    if result.duplicated(['trajectory', 'tick']).any():
        raise ValueError('Duplicate trajectory samples on the evaluation clock')
    if not np.allclose(result.t, result.tick*step, atol=1e-7, rtol=0):
        raise ValueError('Trajectory is off the frozen sampling grid')
    return result.sort_values(['trajectory', 'tick']).reset_index(drop=True)


def network(path):
    node = ET.parse(path).getroot()
    lanes = {}
    edges = {}
    for edge in node.findall('edge'):
        ident = edge.get('id')
        edges[ident] = edge
        for lane in edge.findall('lane'):
            shape = np.array([[float(x) for x in pair.split(',')[:2]]
                              for pair in lane.get('shape').split()])
            lanes[lane.get('id')] = (ident, shape)
    connections = [c.attrib for c in node.findall('connection')]
    junction = node.find("junction[@id='J2']")
    return lanes, edges, connections, junction


def routes(path):
    root = ET.parse(path).getroot()
    definitions = {r.get('id'): r.get('edges').split() for r in root.findall('route')}
    # The TraCI runner instantiates vehicles from named route_<vehicle-id> definitions.
    result = {key.removeprefix('route_'):value for key,value in definitions.items() if key.startswith('route_')}
    seen = set()
    for vehicle in root.findall('vehicle'):
        ident = vehicle.get('id')
        if ident in seen:
            raise ValueError(f'Duplicate vehicle in routes: {ident}')
        seen.add(ident)
        route = vehicle.find('route')
        result[ident] = route.get('edges').split() if route is not None else definitions[vehicle.get('route')]
    return result


def distance(points, shape, infinite=False):
    delta = np.diff(shape, axis=0)
    valid = (delta**2).sum(axis=1) > 0
    delta = delta[valid]
    offset = points[:, None, :]-shape[:-1][valid]
    projection = (offset*delta).sum(axis=-1)/(delta**2).sum(axis=-1)
    if not infinite:
        projection = projection.clip(0, 1)
    return np.linalg.norm(offset-projection[..., None]*delta, axis=-1).min(axis=1)


def lane_residuals(frame, lanes, vehicle_routes, side):
    parts = []
    if side == 'simulated':
        groups = frame[frame.native_lane.isin(lanes)].groupby('native_lane')
        for lane, rows in groups:
            parts.append(pd.DataFrame({'lane': lane, 'residual_m': distance(rows[['x','y']].to_numpy(), lanes[lane][1])}))
    else:
        # Restrict candidate lanes to the vehicle's assigned route and the calibrated road geometry.
        for ident, rows in frame.groupby('trajectory'):
            allowed = set(vehicle_routes.get(ident, ()))
            options = [(lane, shape) for lane,(edge,shape) in lanes.items() if edge in allowed]
            if options:
                xy = rows[['x','y']].to_numpy()
                values = np.column_stack([distance(xy, shape) for _,shape in options])
                best = values.argmin(axis=1)
                parts.append(pd.DataFrame({'lane':np.array([lane for lane,_ in options])[best],
                                           'residual_m':values[np.arange(len(best)),best]}))
    if not parts:
        return []
    return [dict(source=side,lane=lane,n=len(g),p50_m=float(g.residual_m.median()),
                 p95_m=float(g.residual_m.quantile(.95)))
            for lane,g in pd.concat(parts).groupby('lane')]


def cross(track, section, horizon=None):
    event = sample_crossing(track, gate(section)) if track is not None else None
    return event if event is not None and (horizon is None or event[0] <= horizon) else None


def stop_cross(track, line, side):
    if track is None:
        return None
    a,b = np.array(line)
    vector = b-a
    length = np.linalg.norm(vector)
    along = ((track[['x','y']].to_numpy()-a)*vector).sum(axis=1)/length
    offset = track[['x','y']].to_numpy()-a
    normal = np.array([-vector[1],vector[0]])/length
    if normal @ {'N':(0,-1),'S':(0,1),'W':(1,0),'E':(-1,0)}[side] < 0:
        normal *= -1
    projected = track.assign(x=offset@normal,y=along)
    return cross(projected, ['x',0,1,-2,length+2])


def gap_series(frame, cohort, cfg, step):
    ymin,ymax = cfg['gap_range_y_m']
    low,high = cfg['gap_section_y_m']
    t0,t1 = cfg['gap_window_s']
    ids = cohort.loc[cohort.approach.eq('N') & cohort.exit_side.eq('E'),'trajectory']
    local = frame[frame.lane.eq(cfg['gap_lane']) & frame.y.between(ymin,ymax) &
                  frame.t.between(t0,t1) & frame.speed.lt(cfg['gap_stop_speed_m_s']) &
                  frame.trajectory.isin(ids)].copy()
    local['length_m'] = local.trajectory.map(cohort.set_index('trajectory').length_m)
    local = local.sort_values(['tick','y','trajectory'])
    tick = local.groupby('tick')
    local['front_id'] = tick.trajectory.shift()
    local['front_y'] = tick.y.shift()
    spacing = local.y-local.front_y
    local['head_spacing_m'] = spacing
    local['net_gap_m'] = spacing-tick.length_m.shift()
    # Measure only adjacent stopped vehicles spanning part of the GAR connection.
    spanning = local[local.front_y.lt(high) & local.y.gt(low) &
                     local.front_y.le((low+high)/2) & local.y.ge((low+high)/2)]
    return spanning.drop_duplicates('tick')[['tick','front_id','trajectory','head_spacing_m','net_gap_m']]


def dynamic(frame, cohort, passages, rules):
    times = np.arange(*rules['dynamic_window_s'], rules['dynamic_sample_s'])
    lanes = sorted(set(rules['queue']['simulated_lane_codes'].values()))
    queues = region_queue(frame, cohort, rules['queue'], times, rules['step_s'])
    discharge = np.column_stack([np.searchsorted(sorted(e[0] for e in passages.values()
                                                       if e is not None and e[2]==lane),times,side='right')
                                 for lane in lanes])
    return times, lanes, queues, discharge


def inversion_count(a, b):
    ids = sorted(a.keys() & b.keys())
    return sum((a[i]-a[j])*(b[i]-b[j]) < 0 for i,j in combinations(ids,2)), len(ids)


def summarize_errors(values):
    values = np.asarray(values, dtype=float)
    return dict(n=len(values),mae=float(np.abs(values).mean()) if len(values) else None,
                bias=float(values.mean()) if len(values) else None,
                rmse=float(np.sqrt(np.mean(values**2))) if len(values) else None)


def protected_conflicts(states, links, junction):
    internal = junction.get('intLanes').split()
    index = {c['via']:int(c['linkIndex']) for c in links}
    pairs = set()
    for request in junction.findall('request'):
        lane = internal[int(request.get('index'))]
        if lane in index:
            for other, bit in zip(internal, reversed(request.get('foes'))):
                if bit == '1' and other in index and index[other] != index[lane]:
                    pairs.add(tuple(sorted((index[lane],index[other]))))
    return sum(any(state[i]==state[j]=='G' for i,j in pairs) for state in states)


def timing_rows(stop_events, tracks, cohort, links, signals, cfg, horizon):
    rows, red = [], []
    lane_links = {c['via']:int(c['linkIndex']) for c in links}
    time = signals.time_s.to_numpy()
    states = signals.state.to_numpy()
    for (approach, exit_side), cars in cohort.groupby(['approach','exit_side']):
        movement = f'{approach}_to_{exit_side}'
        group = [c for c in links if c['from']==f'{approach}_in' and c['to']==f'J2_{exit_side}_out']
        if not group:
            continue
        indexes = [int(c['linkIndex']) for c in group]
        open_ = np.array([any(state[i] in 'Gg' for i in indexes) for state in states])
        starts = time[open_ & ~np.r_[False,open_[:-1]]]
        for source in stop_events:
            events = [(e[0],ident,e[2]) for ident in cars.trajectory
                      if (e:=stop_events[source].get(ident)) is not None]
            for t,ident,lane in events:
                actual = lane_links.get(lane)
                chosen = [actual] if actual in indexes else indexes
                lo = max(0,np.searchsorted(time,t-cfg['red_tolerance_s'],side='right')-1)
                hi = max(lo+1,np.searchsorted(time,t+cfg['red_tolerance_s'],side='right'))
                if all(state[i]=='r' for state in states[lo:hi] for i in chosen):
                    red.append(dict(source=source,movement=movement,trajectory=ident,t_s=t,
                                    category='RTOR' if group[0]['dir']=='r' else 'non_right'))
            for k,start in enumerate(starts):
                end = starts[k+1] if k+1<len(starts) else min(time[-1],horizon)
                if end<=start:
                    continue
                for lane in ('all',11,12) if movement=='N_to_E' else ('all',):
                    hits = sorted((t,ident) for t,ident,l in events
                                  if start<=t<end and (lane=='all' or l==lane))
                    first,last = (hits[0][0],hits[-1][0]) if hits else (None,None)
                    startup = None
                    queued_times = []
                    for crossing_t, ident in hits:
                        track = tracks[source][ident]
                        pre = track[track.t.between(start-cfg['min_queued_before_start_s'],start)]
                        if pre.empty or pre.speed.max()>=cfg['gap_stop_speed_m_s']:
                            continue
                        queued_times.append(crossing_t)
                        if ident==hits[0][1]:
                            moving = track[track.t.between(start,crossing_t) & track.speed.ge(cfg['start_speed_m_s'])]
                            if not moving.empty:
                                startup = float(moving.t.iloc[0])
                    gaps = np.diff(queued_times)[cfg['saturation_skip_headways']:]
                    gaps = gaps[(gaps>0)&(gaps<=cfg['max_saturation_headway_s'])]
                    rows.append(dict(source=source,movement=movement,lane=lane,cycle=k+1,
                                     start_s=start,end_s=end,right_censored=k+1==len(starts),
                                     count=len(hits),first_cross_s=first,last_cross_s=last,
                                     first_start_s=startup,saturation_headway_n=len(gaps),
                                     saturation_headway_s=float(np.median(gaps)) if len(gaps) else None))
    return rows,red
