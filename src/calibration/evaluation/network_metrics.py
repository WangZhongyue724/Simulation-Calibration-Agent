"""Supplemental road-network metrics. These checks are independent of the frozen score.

obs_data and sim_outputs accept standard trajectory DataFrames or mappings with
trajectories, cohort, routes, and optional start_lanes / target_lanes mappings.
A simulation mapping may also include a phase log under signals.
"""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from src.calibration.evaluation import extractors as ex

DEFAULT_REFERENCE = Path(__file__).resolve().parents[3] / 'configs/calibration/j2_network_reference.json'
MISSING = 'unverified_missing_reference'


def load_reference(reference):
    if isinstance(reference, dict):
        data = json.dumps(reference, sort_keys=True).encode()
        return reference, {'status': 'loaded', 'sha256': hashlib.sha256(data).hexdigest()}
    path = Path(reference) if reference is not None else None
    if path is None or not path.is_file():
        return {}, {'status': 'missing', 'evidence_source': MISSING}
    data = path.read_bytes()
    return json.loads(data), {'status': 'loaded', 'sha256': hashlib.sha256(data).hexdigest()}


class Network:
    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.lanes, self.edges, self.internal = {}, {}, set()
        for edge in root.findall('edge'):
            edge_id = edge.attrib['id']
            if edge.get('function') == 'internal':
                self.internal.add(edge_id)
            by_index = self.edges[edge_id] = {}
            for lane in edge.findall('lane'):
                attrs = lane.attrib
                lane_id = attrs['id']
                shape = np.array([[float(x) for x in pair.split(',')[:2]]
                                  for pair in attrs['shape'].split()])
                by_index[int(attrs['index'])] = lane_id
                self.lanes[lane_id] = (edge_id, shape, attrs)
        self.connections = []
        self.links = defaultdict(list)
        self.internal_successors = defaultdict(dict)
        for node in root.findall('connection'):
            link = node.attrib
            start, end = link['from'], link['to']
            src = self.edges.get(start, {}).get(int(link['fromLane']))
            dst = self.edges.get(end, {}).get(int(link['toLane']))
            self.connections.append((src, dst, link))
            if src and dst:
                via = link.get('via')
                self.links[start, end].append((src, dst, via))
                if start in self.internal:
                    self.internal_successors[src][dst] = via

    def chain(self, via, destination):
        result, seen = [], set()
        while via and via in self.lanes and via not in seen:
            result.append(via)
            seen.add(via)
            via = self.internal_successors.get(via, {}).get(destination)
        return result

    def permits(self, lane, vehicle_class):
        attrs = self.lanes[lane][2]
        allow = attrs.get('allow', 'all').split()
        deny = attrs.get('disallow', '').split()
        return bool({'all', vehicle_class}.intersection(allow)) and not {'all', vehicle_class}.intersection(deny)

    def lateral(self, lane_set, edge, vehicle_class):
        by_index = self.edges[edge]
        reached = set(lane_set)
        backlog = list(reached)
        while backlog:
            lane = backlog.pop()
            attrs = self.lanes[lane][2]
            index = int(attrs['index'])
            for direction, shift in (('changeLeft', 1), ('changeRight', -1)):
                adjacent = by_index.get(index + shift)
                permissions = attrs.get(direction, 'all').split()
                if (adjacent and adjacent not in reached and self.permits(adjacent, vehicle_class)
                        and {'all', vehicle_class}.intersection(permissions)):
                    reached.add(adjacent)
                    backlog.append(adjacent)
        return reached

    def section_lanes(self, section):
        edge = section.get('edge')
        if not edge:
            return []
        geometry = section.get('section')
        if geometry is None:
            return list(self.edges.get(edge, {}).values())
        axis, pos, _, low, high = geometry
        u = 0 if axis == 'x' else 1
        lanes = []
        for lane in self.edges.get(edge, {}).values():
            shape = self.lanes[lane][1]
            for start, end in zip(shape, shape[1:]):
                if (start[u]-pos)*(end[u]-pos)>0 or start[u]==end[u]:
                    continue
                cross = start[1-u] + (pos-start[u])/(end[u]-start[u])*(end[1-u]-start[1-u])
                if low <= cross <= high:
                    lanes.append(lane)
                    break
        return lanes


EMPTY = pd.DataFrame(columns=['trajectory','t','x','y','speed','lane'])


def inputs(data):
    if isinstance(data, pd.DataFrame):
        return {'trajectories': data}
    return data or {}


def identities(data):
    cohort = data.get('cohort')
    if cohort is None:
        tracks = data.get('trajectories',EMPTY)
        fields = [k for k in ('approach','exit_side','length_m','sumo_vclass') if k in tracks]
        if not fields:
            return {}
        cohort = tracks[['trajectory',*fields]].drop_duplicates('trajectory')
    return {row['trajectory']: row for row in cohort.to_dict('records')}


def movement(vehicle):
    return f"{vehicle['approach']}_to_{vehicle['exit_side']}" if {'approach','exit_side'} <= vehicle.keys() else None


def configured_routes(config):
    return config.get('movement_routes', {})


def trajectory_routes(data, config, people):
    routes = dict(data.get('routes', {}))
    for ident, vehicle in people.items():
        if ident not in routes and (key := movement(vehicle)) in configured_routes(config):
            routes[ident] = configured_routes(config)[key]
    return routes


def stats(values, half_width):
    values = np.asarray(values)
    return dict(n=len(values), mae_m=float(values.mean()) if len(values) else None,
                p95_m=float(np.quantile(values,.95)) if len(values) else None,
                max_m=float(values.max()) if len(values) else None,
                exceed_half_lane_rate=float((values>half_width).mean()) if len(values) else None)


def lane_labels(series):
    return series.astype(str).str.replace(r'(?<=\d)\.0+$','',regex=True)


def approach_lane_count_match(net, obs, config, people):
    rows = {}
    for name, ref in config.get('expected_lane_counts', {}).items():
        sim = len(net.section_lanes(ref))
        expected = ref.get('count')
        evidence = ref.get('evidence_source', MISSING)
        sample_count = None
        if ref.get('section') and {'lane','trajectory'} <= set(obs.columns):
            axis, pos, _, low, high = ref['section']
            lateral = 'y' if axis=='x' else 'x'
            mask = obs[axis].sub(pos).abs().le(ref.get('sample_radius_m', 3)) & obs[lateral].between(low,high)
            if 'cohort_field' in ref and people:
                attr = ref['cohort_field']
                mask &= obs.trajectory.map({i:v.get(attr) for i,v in people.items()}).eq(ref['side'])
            labels = lane_labels(obs.lane)
            sampled = labels[mask & obs.lane.notna() & ~labels.isin({'0',''})]
            sample_count = int(sampled.nunique()) if len(sampled) else None
        if expected is None and sample_count is not None:
            expected, evidence = sample_count, 'observed_section_lane_clusters'
        rows[name] = dict(obs_lanes=expected, sim_lanes=sim, observed_lane_clusters=sample_count,
                          evidence_source=evidence, matched=None if expected is None else sim==expected)
    checked = [row['matched'] for row in rows.values() if row['matched'] is not None]
    return dict(match_rate=sum(checked)/len(checked) if checked else None, sections=rows,
                checked_sections=len(checked), total_sections=len(rows),
                mismatches=[name for name,row in rows.items() if row['matched'] is False],
                evidence_source='per_section' if checked else MISSING)


def lane_level_static_reachability(net, data, config, people, routes):
    cases = [{'id':i,'edges':edges,'start_lane':data.get('start_lanes',{}).get(i),
              'target_lane':data.get('target_lanes',{}).get(i),
              'vehicle_class':people.get(i,{}).get('sumo_vclass','passenger')}
             for i,edges in sorted(routes.items())]
    cases.extend(config.get('reachability_checks',[]))
    if not cases:
        cases = [{'id':key,'edges':edges} for key,edges in configured_routes(config).items()]
    edge_ok, reachable, impossible, disconnected = 0, 0, [], set()
    for case in cases:
        path = list(case['edges'])
        klass = case.get('vehicle_class','passenger')
        start = case.get('start_lane')
        target = case.get('target_lane')
        missing = [(a,b) for a,b in zip(path,path[1:]) if not net.links.get((a,b))]
        disconnected.update(missing)
        valid = bool(path) and all(edge in net.edges for edge in path) and not missing
        edge_ok += valid
        if valid and start in net.lanes:
            edge = net.lanes[start][0]
            if edge in path:
                path = path[path.index(edge):]
            elif edge in net.internal:
                outgoing = [(a,b) for a,b in net.links if a==edge and b in path]
                if outgoing:
                    path = [edge,*path[path.index(outgoing[0][1]):]]
        lanes = set()
        blocked = None
        if valid:
            lanes = {i for i in net.edges[path[0]].values() if net.permits(i,klass)
                     and (start is None or i==start)}
            for a,b in zip(path,path[1:]):
                if a not in net.internal:
                    lanes = net.lateral(lanes,a,klass)
                lanes = {dst for src,dst,via in net.links[a,b]
                         if src in lanes and net.permits(dst,klass)
                         and (not via or (via in net.lanes and all(net.permits(i,klass) for i in net.chain(via,dst))))}
                if not lanes:
                    blocked = [a,b]
                    break
            if target and lanes and path[-1] not in net.internal:
                lanes = net.lateral(lanes,path[-1],klass)
        ok = bool(lanes) and (target is None or target in lanes)
        reachable += ok
        if not ok:
            impossible.append(dict(id=case['id'],edges=case['edges'],start_lane=start,target_lane=target,
                                   blocked_pair=blocked or (list(missing[0]) if missing else None)))
    direct_pairs = {(a,b) for a,b,_ in net.connections}
    split = {}
    for name, chains in config.get('split_direct_checks',{}).items():
        details = [{'lanes':chain,'reachable':len(chain)>=2 and
                    all((a,b) in direct_pairs for a,b in zip(chain,chain[1:]))} for chain in chains]
        split[name] = dict(rate=sum(x['reachable'] for x in details)/len(details) if details else None, chains=details)
    return dict(route_coverage=edge_ok/len(cases) if cases else None,
                disconnected_pairs=[list(x) for x in sorted(disconnected)],
                lane_reachability_rate=reachable/len(cases) if cases else None,
                split_direct_reachability=split, checked=len(cases), unreachable=impossible,
                evidence_source='network_connections_and_route_requirements' if cases else MISSING)


def paths_by_pair(net):
    return {key:{via:net.chain(via,dst) for _,dst,via in links if via in net.lanes}
            for key,links in net.links.items() if key[0] not in net.internal}


def lane_centerline_lateral_offset(net, obs, routes, people, config, paths, *, sample_batches=None):
    half = config.get('half_lane_width_m',1.75)
    scopes = config.get('lateral_scopes',{})
    overall, approaches = [], {name:[] for name in scopes}
    excluded = 0
    mode = set()
    for ident, rows in obs.groupby('trajectory',sort=False):
        approach = people.get(ident,{}).get('approach')
        route = routes.get(ident,[])
        scope = scopes.get(approach)
        if scope:
            xmin,xmax,ymin,ymax = scope['roi']
            chosen = rows.x.between(xmin,xmax)&rows.y.between(ymin,ymax)
            excluded += int((~chosen).sum())
            rows = rows[chosen]
            edges = set(scope['edges'])
        else:
            edges = set(route)
        if rows.empty:
            continue
        lanes = {lane for edge in edges for lane in net.edges.get(edge,{}).values()}
        for pair in zip(route,route[1:]):
            if not set(pair)<=edges:
                continue
            for chain in paths.get(pair,{}).values():
                lanes.update(chain)
        if not lanes:
            if scope:
                excluded += len(rows)
                continue
            lanes = {i for i,(edge,_,_) in net.lanes.items() if edge not in net.internal}
            mode.add('nearest_network_centerline')
        else:
            mode.add('configured_approach_centerline' if scope else 'route_constrained_centerline')
        points = rows[['x','y']].to_numpy()
        candidates = [ex.distance(points,net.lanes[lane][1]) for lane in sorted(lanes)]
        if candidates:
            distances = np.min(candidates,axis=0)
            overall.extend(distances)
            if approach is not None:
                approaches.setdefault(approach,[]).extend(distances)
            if sample_batches is not None:
                sample_batches.append(pd.DataFrame({
                    'trajectory':ident, 'approach':approach,
                    'time_s':rows.t.to_numpy(), 'residual_m':distances,
                }))
    return dict(overall=stats(overall,half), by_approach={a:stats(d,half) for a,d in sorted(approaches.items())},
                outside_scope_samples=excluded,
                half_lane_width_m=half, evidence_source='+'.join(sorted(mode)) if overall else MISSING)


def normal_for_line(line, direction):
    start, end = np.asarray(line,dtype=float)
    v = end-start
    normal = np.array([-v[1],v[0]])/np.linalg.norm(v)
    return normal if normal @ direction >= 0 else -normal


def historical_stopline_check(obs, people, approach, ref, direction, policy, step):
    """One observed lead vehicle per lane and red cycle, with evidence-aware inference."""
    windows = ref.get('observed_red_windows', [])
    result = dict(status='pending', reason=None, lanes={}, samples=[], candidate_line=None)
    line = ref.get('line')
    if not line or ref.get('evidence_source') not in policy['accepted_history_sources']:
        return {**result,'reason':'unverified_historical_line'}
    if not windows or ref.get('red_window_evidence_source') not in policy['accepted_red_sources']:
        return {**result,'reason':'missing_verified_red_windows'}
    if any(end <= start for start,end in windows) or any(
            earlier[1]>later[0] for earlier,later in zip(windows,windows[1:])):
        raise ValueError(f'Invalid observed red windows for {approach}')
    start,end = np.asarray(line)
    normal = normal_for_line(line,direction)
    unit = direction/np.linalg.norm(direction)
    tangent = (end-start)/np.linalg.norm(end-start)
    side = obs.trajectory.map({ident:row.get('approach') for ident,row in people.items()})
    sample = obs.loc[side.eq(approach) & obs.lane.notna()].copy()
    sample['lane'] = lane_labels(sample.lane)
    p = sample[['x','y']].to_numpy()-start
    sample['gap_m'] = -(p@normal)/(normal@unit)
    lateral = p@tangent
    sample = sample[~sample.lane.isin({'0',''}) & (lateral>=-1) & (lateral<=np.linalg.norm(end-start)+1)
                    & sample.gap_m.between(-policy['downstream_search_m'],policy['upstream_search_m'])]
    excluded = {ident for ident,row in people.items() if
                row.get('exit_side') in ref.get('exclude_exit_sides',[]) or
                row.get('input_source')=='first_observed_inside' or row.get('is_initial_connector',False)}
    for cycle,(red_start,red_end) in enumerate(windows,1):
        near = sample[sample.t.between(red_start,red_end+policy.get('post_red_start_search_s',0),
                                       inclusive='left')]
        heads = near.sort_values(['gap_m','trajectory']).drop_duplicates(['t','lane'])
        for lane, stream in heads.groupby('lane'):
            stream = stream.sort_values('t')
            ticks = np.rint(stream.t/step)
            stopped = stream.speed.le(policy['stop_speed_m_s']) & ~stream.trajectory.isin(excluded)
            breaks = ticks.diff().ne(1) | stream.trajectory.ne(stream.trajectory.shift()) | ~stopped
            for _,episode in stream[stopped].groupby(breaks.cumsum()):
                last = float(episode.t.iloc[-1])
                before_release = episode[episode.t.lt(red_end)]
                if (len(before_release)*step+1e-8 < policy['min_stop_s'] or
                        red_end-last > policy['red_tail_search_s']):
                    continue
                tail = episode[episode.t.gt(last-policy['position_window_s']+1e-8)]
                row = dict(lane=lane,cycle=cycle,trajectory=str(episode.trajectory.iloc[-1]),
                           t_s=last,signed_gap_m=float(tail.gap_m.median()))
                if result['samples'] and (result['samples'][-1]['cycle'],result['samples'][-1]['lane'])==(cycle,lane):
                    result['samples'][-1] = row
                else:
                    result['samples'].append(row)
    by_lane = defaultdict(list)
    for row in result['samples']:
        by_lane[row['lane']].append(row['signed_gap_m'])
    for lane in map(str,ref.get('observed_lane_codes',[])):
        by_lane.setdefault(lane,[])
    reviews, support_lanes = [], []
    for lane,gaps in sorted(by_lane.items()):
        values = np.array(gaps)
        absolute = np.abs(values)
        median = float(np.median(absolute)) if len(values) else None
        p90 = float(np.quantile(absolute,.9)) if len(values) else None
        signed = float(np.median(values)) if len(values) else None
        share = float((values<0).mean()) if len(values) else None
        status = 'pending'
        if len(values)>=policy['min_cycles']:
            status = ('pass' if median<=policy['median_abs_max_m'] and p90<=policy['p90_abs_max_m']
                      else 'review_required')
        if status=='review_required' and share>=policy['same_direction_min_rate'] and signed < -policy['median_abs_max_m']:
            reviews.extend(values[values<0])
            support_lanes.append(lane)
        result['lanes'][lane] = dict(status=status,cycles=len(values),median_signed_gap_m=signed,
                                    median_abs_gap_m=median,p90_abs_gap_m=p90,downstream_share=share)
    statuses = {row['status'] for row in result['lanes'].values()}
    result['status'] = ('review_required' if 'review_required' in statuses else
                        'pass' if statuses=={'pass'} else 'pending')
    result['reason'] = {'review_required':'threshold_exceeded', 'pass':'within_threshold',
                        'pending':'insufficient_cycles'}[result['status']]
    if len(support_lanes)>=min(policy['min_support_lanes'],len(result['lanes'])) and reviews:
        distance = -float(np.quantile(reviews,.9))
        result.update(candidate_line=(np.asarray(line)+distance*unit).tolist(),
                      candidate_shift_downstream_m=distance,
                      candidate_support_lanes=support_lanes,
                      candidate_evidence_source='observed_queue_head_near_line_quantile',
                      candidate_status='requires_separate_cycle_verification')
    return result


def stopline_and_section_offset(net, obs, people, config):
    rows = {}
    for name, ref in config.get('stopline_references',{}).items():
        lanes = [net.lanes[i][1] for i in net.edges.get(ref['edge'],{}).values()]
        if not lanes:
            rows[name] = dict(offset_m=None, evaluation_section_offset_m=None, evidence_source=MISSING)
            continue
        ends = np.array([shape[-1] for shape in lanes])
        direction = np.mean([shape[-1]-shape[-2] for shape in lanes],axis=0)
        line, evidence = ref.get('line'), ref.get('evidence_source',MISSING)
        shift, sample_count = None, 0
        reference_line = line or ref.get('evaluation_line')
        policy = config.get('stopline_validation')
        if not policy and reference_line is not None and ref.get('observed_red_windows') and evidence!='registered_historical_aerial':
            direction_normal = normal_for_line(reference_line,direction)
            base = np.asarray(reference_line)
            tangent = (base[1]-base[0])/np.linalg.norm(base[1]-base[0])
            position = obs[['x','y']].to_numpy()-base[0]
            longitudinal, lateral = position@direction_normal, position@tangent
            red = np.zeros(len(obs),dtype=bool)
            for first,last in ref['observed_red_windows']:
                red |= obs.t.between(first,last,inclusive='left').to_numpy()
            side = obs.trajectory.map({k:v.get('approach') for k,v in people.items()})
            mask = (red & obs.speed.le(config.get('queue_speed_m_s',.5)) & side.eq(name)
                    & (longitudinal>=-ref.get('queue_search_m',25)) & (longitudinal<=1)
                    & (lateral>=-1) & (lateral<=np.linalg.norm(base[1]-base[0])+1))
            heads = obs.loc[mask,['t','lane']].assign(longitudinal=longitudinal[mask])
            upstream = -heads.groupby(['t','lane']).longitudinal.max()
            if len(upstream):
                shift = -float(upstream.quantile(.10))
                line = (base+direction_normal*shift).tolist()
                evidence, sample_count = 'observed_queue_head_p10',len(upstream)
        def offset(target):
            return float(np.max(np.abs((ends-np.asarray(target)[0])@normal_for_line(target,direction)))) if target else None
        rows[name] = dict(offset_m=offset(line),evaluation_section_offset_m=offset(ref.get('evaluation_line')),
                          evidence_source=evidence if line else MISSING, queue_head_samples=sample_count,
                          inferred_shift_m=shift)
        if policy:
            rows[name]['historical_line_validation'] = historical_stopline_check(
                obs,people,name,ref,direction,policy,config.get('step_s',.1))
    return dict(approaches=rows,evidence_source='per_approach' if rows else MISSING)


def turn_bay_length_error(net, config):
    out = {}
    for key,ref in config.get('turn_bay_references',{}).items():
        lanes = ref.get('lanes',[])
        sim = sum(float(net.lanes[lane][2]['length']) for lane in lanes) if lanes and all(i in net.lanes for i in lanes) else None
        truth = ref.get('ref_length_m')
        error = sim-truth if sim is not None and truth is not None else None
        out[key] = dict(sim_length_m=sim,ref_length_m=truth,error_m=error,
                        evidence_source=ref.get('evidence_source',MISSING) if truth is not None else MISSING,
                        status='measured' if error is not None else ('missing_network_geometry' if sim is None else 'missing_reference'))
    return dict(bays=out,evidence_source='per_bay' if out else MISSING)


def project(points, shape):
    starts, delta = shape[:-1], np.diff(shape,axis=0)
    sizes = np.linalg.norm(delta,axis=1)
    valid = sizes>0
    starts, delta, sizes = starts[valid], delta[valid], sizes[valid]
    if not len(sizes):
        return np.zeros(len(points)),np.full(len(points),np.inf)
    offset = points[:,None,:]-starts
    along = ((offset*delta).sum(axis=2)/(sizes**2)).clip(0,1)
    residual = np.linalg.norm(offset-delta*along[:,:,None],axis=2)
    best = residual.argmin(axis=1)
    indexes = np.arange(len(points))
    return np.r_[0,np.cumsum(sizes)][best]+along[indexes,best]*sizes[best],residual[indexes,best]


def queue_pairs(frame, seam, lengths, speed):
    if frame.empty:
        return pd.DataFrame({'t':pd.Series(dtype=float), 'follower':pd.Series(dtype=object),
                             'leader':pd.Series(dtype=object), 'gap':pd.Series(dtype=float),
                             'queued':pd.Series(dtype=bool)})
    queue = frame.sort_values(['t','station','trajectory']).copy()
    queue[['leader','front','leader_speed']] = queue.groupby('t')[['trajectory','station','speed']].shift(-1)
    queue = queue[queue.station.le(seam)&queue.front.ge(seam)].copy()
    queue['gap'] = queue.front-queue.station-queue.leader.map(lengths)
    queue['queued'] = queue.speed.le(speed)&queue.leader_speed.le(speed)
    return queue.rename(columns={'trajectory':'follower'})[['t','follower','leader','gap','queued']].dropna(subset=['gap'])


def internal_connection_continuity(net, obs, sim, routes, people, config):
    duration = config.get('gap_excess_threshold_s',2.0)
    excess_threshold = config.get('gap_excess_threshold_m',14.0)
    step = config.get('step_s',.1)
    pad = config.get('connection_queue_radius_m',28.0)
    half = config.get('half_lane_width_m',1.75)
    speed = config.get('queue_speed_m_s',.5)
    lengths = {key:row['length_m'] for key,row in people.items() if 'length_m' in row and pd.notna(row['length_m'])}
    sim_by_lane = {i:g for i,g in sim.groupby('lane')}
    users = defaultdict(set)
    for ident, path in routes.items():
        for pair in zip(path,path[1:]):
            users[pair].add(ident)
    reports, flagged = {}, []
    observed_by_pair = {}
    for source,dest,link in net.connections:
        via = link.get('via')
        if not source or not dest or via not in net.lanes or net.lanes[source][0] in net.internal:
            continue
        a,b = link['from'],link['to']
        if (a,b) not in observed_by_pair:
            observed_by_pair[a,b] = obs[obs.trajectory.isin(users[a,b])] if routes else obs
        observed_tracks = [observed_by_pair[a,b]]
        chain = net.chain(via,dest)
        for connector in chain:
            lane_ids = [source,*chain,dest]
            shapes = [net.lanes[i][1] for i in lane_ids]
            arc = [float(np.linalg.norm(np.diff(shape,axis=0),axis=1).sum()) for shape in shapes]
            idx = lane_ids.index(connector)
            seam = sum(arc[:idx])+arc[idx]/2
            shape = np.concatenate(shapes)
            shadow = []
            for lane in lane_ids:
                if lane in sim_by_lane:
                    samples = sim_by_lane[lane]
                    if users[a,b]:
                        samples = samples[samples.trajectory.isin(users[a,b])]
                    shadow.append(samples)
            def measure(samples, radius):
                if not samples:
                    return queue_pairs(EMPTY,seam,lengths,speed)
                data = pd.concat(samples,ignore_index=True)
                point = net.lanes[connector][1].mean(axis=0)
                data = data[(data.x-point[0]).abs().le(pad*1.3)&(data.y-point[1]).abs().le(pad*1.3)].copy()
                data['station'], distance = project(data[['x','y']].to_numpy(),shape)
                data = data[(distance<=radius)&data.station.sub(seam).abs().le(pad)]
                return queue_pairs(data,seam,lengths,speed)
            actual, replay = measure(observed_tracks,half), measure(shadow,half)
            paired = actual.merge(replay,on=['t','follower','leader'],suffixes=('_obs','_sim'))
            excess = paired[paired.queued_obs & paired.queued_sim].copy()
            excess['excess_m'] = excess.gap_sim-excess.gap_obs
            above = sorted(set(np.rint(excess.loc[excess.excess_m>excess_threshold,'t']/step).astype(int)))
            longest, streak, last = 0,0,None
            for tick in above:
                streak = streak+1 if last is not None and tick==last+1 else 1
                longest = max(streak,longest)
                last = tick
            gap_duration = longest*step if len(excess) else None
            if gap_duration is not None and gap_duration+1e-8>=duration:
                flagged.append(connector)
            physical = {label:frame.gap.to_list() for label,frame in (('observed',actual),('simulated',replay))}
            peak = (excess.loc[excess.excess_m.idxmax(),
                               ['t','follower','leader','gap_obs','gap_sim','excess_m']].to_dict()
                    if len(excess) else None)
            reports[connector] = dict(via_id=connector,from_lane=source,to_lane=dest,
                matched_queue_samples=len(excess), physical_pairs={k:len(v) for k,v in physical.items()},
                longest_gap_excess_s=gap_duration, peak_paired_gap=peak,
                max_gap_m=float(replay.loc[replay.queued,'gap'].max()) if replay.queued.any() else None,
                min_physical_bumper_gap_m={k:min(v) if v else None for k,v in physical.items()},
                max_physical_bumper_gap_m={k:max(v) if v else None for k,v in physical.items()},
                evidence_source='paired_trajectory_queue' if len(excess) else 'unverified_missing_paired_queue')
    gaps = [row['longest_gap_excess_s'] for row in reports.values() if row['longest_gap_excess_s'] is not None]
    def extrema(field,op,side=None):
        values = [row[field] if side is None else row[field][side] for row in reports.values()]
        usable = [v for v in values if v is not None]
        return op(usable) if usable else None
    return dict(connections=reports, checked_connections=len(gaps), total_connections=len(reports),
                longest_gap_excess_s=max(gaps) if gaps else None, max_gap_m=extrema('max_gap_m',max),
                exceeded_via_ids=sorted(set(flagged)), gap_excess_threshold_s=duration, gap_excess_threshold_m=excess_threshold,
                min_physical_bumper_gap_m={s:extrema('min_physical_bumper_gap_m',min,s) for s in ('observed','simulated')},
                max_physical_bumper_gap_m={s:extrema('max_physical_bumper_gap_m',max,s) for s in ('observed','simulated')},
                evidence_source='paired_trajectory_queue' if gaps else 'unverified_missing_paired_queue')


def parallel_queue_columns_consistency(net, obs, sim, signals, people, config):
    rows = {}
    speed, half = config.get('queue_speed_m_s',.5), config.get('half_lane_width_m',1.75)
    for name,pair in sorted(config.get('parallel_queue_movements',{}).items()):
        start,end = pair
        matches = [(a,link) for a,_,link in net.connections if a and (link['from'],link['to'])==(start,end)]
        lanes = sorted({a for a,_ in matches})
        links = {int(link['linkIndex']) for _,link in matches if 'linkIndex' in link}
        ids = {i for i,row in people.items() if movement(row)==name}
        result = dict(obs_columns=None,sim_columns=None,matched=None,saturated_ticks=0,
                      eligible_lanes=lanes,evidence_source='unverified_missing_red_queue')
        rows[name] = result
        if not lanes or not links or not ids or signals is None or signals.empty:
            continue
        states = signals.state.fillna('')
        red = np.logical_and.reduce([states.str[idx].str.lower().eq('r').to_numpy() for idx in sorted(links)])
        times = set(np.rint(signals.loc[red,'time_s']/config.get('step_s',.1)).astype(int))
        def stopped(frame):
            rows = frame[frame.trajectory.isin(ids)&frame.speed.le(speed)].copy()
            rows['tick'] = np.rint(rows.t/config.get('step_s',.1)).astype(int)
            return rows[rows.tick.isin(times)].copy()
        o,s = map(stopped,(obs,sim))
        if o.empty:
            continue
        o = o[o.lane.notna()].assign(lane=lambda frame: lane_labels(frame.lane))
        o = o[~o.lane.isin({'0',''})]
        known = config.get('observed_queue_lane_codes',{}).get(name)
        if known is not None:
            o = o[o.lane.isin(map(str,known))]
        s = s[s.lane.isin(lanes)]
        approach_lanes = [net.lanes[i][1] for i in net.edges[start].values()]
        ends = np.array([shape[-1] for shape in approach_lanes])
        direction = np.mean([shape[-1]-shape[-2] for shape in approach_lanes],axis=0)
        direction /= np.linalg.norm(direction)
        lateral = np.array([-direction[1],direction[0]])
        def near_stop(frame):
            points = frame[['x','y']].to_numpy()
            along = (points-ends.mean(axis=0))@direction
            offset = points@lateral
            limits = ends@lateral
            return frame[(along>=-config.get('queue_column_radius_m',45)) & (along<=half)
                         & (offset>=limits.min()-half*2) & (offset<=limits.max()+half*2)]
        o,s = near_stop(o),near_stop(s)
        counts = o.groupby('tick').trajectory.nunique()
        ticks = counts[counts>=config.get('min_saturated_queue_vehicles',2)].index
        if len(ticks):
            oc = o.groupby('tick').lane.nunique().reindex(ticks,fill_value=0)
            sc = s.groupby('tick').lane.nunique().reindex(ticks,fill_value=0)
            a,b = int(oc.max()),int(sc.max())
            result.update(obs_columns=a,sim_columns=b,matched=a==b,saturated_ticks=len(ticks),
                          matched_tick_rate=float(oc.eq(sc).mean()),
                          evidence_source='observed_and_simulated_trajectories_during_candidate_red')
    return dict(movements=rows,evidence_source='per_movement' if rows else MISSING)


def adjacent_intersection_spacing_error(net, config):
    refs = config.get('adjacent_intersection_references',{})
    controllers = {link['tl'] for _,_,link in net.connections if 'tl' in link}
    count = len(config.get('intersections',controllers))
    if not refs:
        return ({'applicable':True,'segments':{},'evidence_source':MISSING}
                if count>1 else {'applicable':False})
    segments = {}
    for name, ref in refs.items():
        lanes = ref.get('lanes',[])
        length = sum(float(net.lanes[i][2]['length']) for i in lanes) if lanes and all(i in net.lanes for i in lanes) else None
        stops = (ref.get('from_stopline'),ref.get('to_stopline'))
        if length is not None and any(line is not None for line in stops):
            length = None
            if all(line is not None for line in stops):
                shape = np.concatenate([net.lanes[i][1] for i in lanes])
                points = np.array([np.asarray(line).mean(axis=0) for line in stops])
                distance, _ = project(points,shape)
                if distance[1]>distance[0]:
                    length = float(distance[1]-distance[0])
        expected = ref.get('reference_m')
        segments[name] = dict(sim_length_m=length,ref_length_m=expected,
            error_m=None if length is None or expected is None else length-expected,
            evidence_source=ref.get('evidence_source',MISSING) if expected is not None else MISSING)
    return dict(applicable=True,segments=segments)


def evaluate_network_reconstruction(net_path, obs_data, sim_outputs=None, reference_config=None):
    config, source = load_reference(reference_config)
    net = Network(net_path)
    observed, simulated = inputs(obs_data),inputs(sim_outputs)
    obs = observed.get('trajectories',EMPTY)
    people = identities(observed)
    routes = trajectory_routes(observed,config,people)
    result = dict(reference=source,
        approach_lane_count_match=approach_lane_count_match(net,obs,config,people),
        lane_level_static_reachability=lane_level_static_reachability(net,observed,config,people,routes),
        lane_centerline_lateral_offset=lane_centerline_lateral_offset(net,obs,routes,people,config,paths_by_pair(net)),
        stopline_and_section_offset=stopline_and_section_offset(net,obs,people,config),
        turn_bay_length_error=turn_bay_length_error(net,config),
        adjacent_intersection_spacing_error=adjacent_intersection_spacing_error(net,config))
    if sim_outputs is None:
        for key in ('internal_connection_continuity','parallel_queue_columns_consistency'):
            result[key] = {'status':'not_evaluated_static_preflight','evidence_source':'requires_simulation'}
    else:
        sim = simulated.get('trajectories',EMPTY)
        result['internal_connection_continuity'] = internal_connection_continuity(net,obs,sim,routes,people,config)
        result['parallel_queue_columns_consistency'] = parallel_queue_columns_consistency(
            net,obs,sim,simulated.get('signals'),people,config)
    return result


def read_start_lanes(path):
    plans = pd.read_csv(path,usecols=['trajectory','lane_hint_id'])
    return plans.dropna().set_index('trajectory').lane_hint_id.to_dict()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--net',required=True,type=Path)
    parser.add_argument('--obs',required=True,type=Path)
    parser.add_argument('--ref',default=DEFAULT_REFERENCE,type=Path)
    parser.add_argument('--cohort',type=Path,help='Defaults to sibling complete_cohort.csv if present')
    parser.add_argument('--routes',type=Path,help='Defaults to sibling complete_cohort.rou.xml if present')
    parser.add_argument('--input-states',type=Path,help='Optional observation-derived starting lane hints')
    args = parser.parse_args()
    reference,_ = load_reference(args.ref)
    obs = pd.read_csv(args.obs)
    if 't' not in obs and 'global_time' in obs:
        origin = reference.get('observation_origin_unix_ms')
        if origin is None:
            parser.error('Trajectory clock requires observation_origin_unix_ms in the reference or normalized t')
        obs = ex.read_observed(args.obs,origin)
    data = {'trajectories':obs}
    for key, explicit, filename, reader in (
        ('cohort',args.cohort,'complete_cohort.csv',pd.read_csv),
        ('routes',args.routes,'complete_cohort.rou.xml',ex.routes),
        ('start_lanes',args.input_states,'input_states.csv',read_start_lanes),
    ):
        path = explicit or args.obs.with_name(filename)
        if explicit or path.is_file():
            data[key] = reader(path)
    print(json.dumps(evaluate_network_reconstruction(args.net,data,reference_config=args.ref),
                     ensure_ascii=False,allow_nan=False,indent=2))


if __name__=='__main__':
    main()
