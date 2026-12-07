"""Reconstruct observation-based trips and run the four-junction signal replay."""

import argparse
from collections import Counter, defaultdict, deque
from functools import lru_cache
import hashlib
from itertools import groupby
import json
import os
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from corridor.reconstruction.build_corridor import ROOT, points, save
from corridor.reconstruction.infer_signal import BASE


NETWORK = BASE / 'network/corridor.net.xml'
MAPPING = BASE / 'review/trajectory_mapping'
SIGNALS = BASE / 'review/signal_refinement'
OUTPUT = BASE / 'review/traffic_replay_20261130'
SUMO = Path(os.environ.get('SUMO_HOME', 'C:/Program Files (x86)/SUMO')) / 'bin/sumo.exe'
WINDOW_SECONDS = (1020, 900)
FEET = 0.3048


class Road:
    def __init__(self, path):
        self.root = ET.parse(path).getroot()
        self.lanes = {}
        self.external = {}
        self.next_edge = defaultdict(set)
        self.previous_edge = defaultdict(set)
        self.internal = {}
        self.connections = defaultdict(set)
        self.road_length = {}
        for edge in self.root.findall('edge'):
            edge_id = edge.get('id')
            lanes = edge.findall('lane')
            self.lanes.update((lane.get('id'), lane.attrib) for lane in lanes)
            if edge.get('from'):
                self.external[edge_id] = edge.attrib
                self.road_length[edge_id] = float(lanes[0].get('length'))
        outgoing = {}
        for con in self.root.findall('connection'):
            src, dst = con.get('from'), con.get('to')
            if src in self.external and dst in self.external:
                self.next_edge[src].add(dst)
                self.previous_edge[dst].add(src)
                index = int(con.get('fromLane'))
                self.connections[src, dst].add(index)
                via = con.get('via')
                if via:
                    self.internal[via] = (src, dst, index)
            elif con.get('via'):
                outgoing[f"{src}_{con.get('fromLane')}"] = con.get('via')
        for via, path_info in tuple(self.internal.items()):
            while via in outgoing and outgoing[via] not in self.internal:
                via = outgoing[via]
                self.internal[via] = path_info
        self.boundary_nodes = {attrs['from'] for edge, attrs in self.external.items()
                               if not self.previous_edge[edge]}

    @lru_cache(maxsize=None)
    def bridge(self, src, dst):
        queue = deque([(src,)])
        visited = {src}
        while queue:
            chain = queue.popleft()
            if chain[-1] == dst:
                return chain
            if len(chain) < 7:
                for step in sorted(self.next_edge[chain[-1]] - visited):
                    queue.append(chain + (step,))
                    visited.add(step)
        return ()

    def route(self, start, track):
        # Keep the strongest chronological chain of observed directed edges.
        # An internal lane contributes the two edges of its actual connection.
        anchors = []
        def edges_at(row):
            edge, lane = row
            return (edge,) if edge in self.external else self.internal.get(lane, ())[:2]

        for edges, samples in groupby(track[['sumo_edge', 'sumo_lane']].itertuples(index=False, name=None), edges_at):
            count = sum(1 for _ in samples)
            for observed in edges:
                if anchors and anchors[-1][0] == observed:
                    anchors[-1][1] += count
                else:
                    anchors.append([observed, count])
        states = {start: (0., (start,))}
        for edge, count in anchors:
            weight = min(count, 150) if count >= 4 else 0.2 * count
            candidates = []
            for score, route in states.values():
                bridge = self.bridge(route[-1], edge)
                if bridge and not set(bridge[1:]).intersection(route):
                    penalty = sum(3 + self.road_length[step] / 10 for step in bridge[1:-1])
                    candidates.append((score + weight - penalty, route + bridge[1:]))
            if candidates:
                candidate = max(candidates)
                if edge not in states or candidate > states[edge]:
                    states[edge] = candidate
        return max(states.values())[1]


def read_observations():
    pairs = ['recording', 'vehicle_id', 'frame_id']
    mapping_meta = json.loads((MAPPING / 'trajectory_mapping.json').read_text(encoding='utf-8'))
    if mapping_meta['net_sha256'] != digest(NETWORK):
        raise ValueError('Trajectory mapping belongs to a different corridor network')
    mapped = pd.read_csv(MAPPING / 'mapped_trajectories.csv.gz')
    raw = pd.read_csv(ROOT / 'data/raw/trajectories.csv',
                      usecols=['global_time', 'vehicle_id', 'frame_id', 'v_length', 'v_width',
                               'v_vel', 'v_class', 'o_zone', 'd_zone'])
    raw['recording'] = raw.global_time - raw.frame_id * 100
    features = raw.drop(columns='global_time')
    data = mapped.merge(features, on=pairs, validate='one_to_one')
    if len(data) != len(raw) or len(data) != len(mapped):
        raise ValueError('Trajectory mapping and raw observation frame sets differ')
    data['tick'] = ((data.global_time - data.recording) // 100 - 1).astype(int)
    return data.sort_values(pairs)


def lane_position(road, lane, station):
    attrs = road.lanes[lane]
    shape_length = np.linalg.norm(np.diff(points(attrs['shape']), axis=0), axis=1).sum()
    return float(np.clip(station / max(shape_length, .01), 0, 1) * float(attrs['length']))


def trip(road, track, period, first_window_tick):
    first_raw = track.iloc[0]
    valid = track.loc[track.sumo_lane.notna() & track.distance_m.le(6)
                      & track.status.ne('opposed_heading')]
    row = {'vehicle_id': int(first_raw.vehicle_id), 'first_seen_s': first_raw.tick / 10,
           'last_seen_s': track.iloc[-1].tick / 10, 'origin_zone': int(first_raw.o_zone),
           'destination_zone': int(first_raw.d_zone)}
    if valid.empty:
        return dict(row, input_status='no_supported_lane')
    first, last = valid.iloc[0], valid.iloc[-1]
    speed = max(0., first.v_vel * FEET)
    source, observed_lane = first.sumo_edge, first.sumo_lane
    start_time = first.tick / 10
    first_connection = None
    if source in road.external:
        lane = int(road.lanes[observed_lane]['index'])
        pos = lane_position(road, observed_lane, first.s_m)
        incoming = road.external[source]['from']
        source_kind = ('external_observation_cut' if incoming in road.boundary_nodes
                       else 'interior_observation_start')
    elif observed_lane in road.internal:
        source, destination, lane = road.internal[observed_lane]
        first_connection = (source, destination)
        length = float(road.lanes[f'{source}_{lane}']['length'])
        setback = min(19., length * .65)
        pos = length - setback
        start_time -= (setback + first.s_m) / max(speed, 3.)
        source_kind = 'upstream_estimate_from_internal_first_frame'
    else:
        return dict(row, input_status='unsupported_internal_connection')
    route = road.route(source, valid)
    if source_kind == 'upstream_estimate_from_internal_first_frame' and (
        len(route) == 1 or route[1] != destination
    ):
        if len(route) == 1:
            route += (destination,)
        else:
            source_kind = 'upstream_estimate_with_ambiguous_initial_turn'
    if first_connection == route[:2]:
        downstream = valid.loc[valid.sumo_edge.eq(first_connection[1])]
        if len(downstream) >= 4 and downstream.iloc[0].tick - first.tick <= 100:
            # The dataset starts beyond the stop line. Seed once at the first
            # observed ordinary lane, and keep all later junctions endogenous.
            seen = downstream.iloc[0]
            route = route[1:]
            source = route[0]
            lane = int(road.lanes[seen.sumo_lane]['index'])
            pos = lane_position(road, seen.sumo_lane, seen.s_m)
            start_time = seen.tick / 10
            speed = max(0., seen.v_vel * FEET)
            source_kind = 'downstream_seed_from_censored_first_frame'
    if first_raw.tick == first_window_tick:
        source_kind = 'window_start_' + source_kind

    verified_exit = not road.next_edge[route[-1]] and (
        last.sumo_edge == route[-1] or last.sumo_lane in road.internal
        and road.internal[last.sumo_lane][1] == route[-1])
    arrival = None
    if not verified_exit and last.sumo_edge == route[-1]:
        arrival = lane_position(road, last.sumo_lane, last.s_m)
        if len(route) == 1 and arrival <= pos + 1.:
            arrival = min(road.road_length[source], pos + 1.)

    if len(route) > 1:
        allowed = road.connections[route[:2]]
        if lane not in allowed:
            length = float(road.lanes[f'{source}_{lane}']['length'])
            if length - pos < 18:
                lane = min(allowed, key=lambda index: abs(index - lane))
    lane_attrs = road.lanes[f'{source}_{lane}']
    speed = min(speed, float(lane_attrs['speed']))
    input_pos_strategy = 'observed_projection_or_internal_back_projection'
    if source_kind == 'external_observation_cut' and road.next_edge[source]:
        # Keep ordinary demand at the entry cut, outside queues already in SUMO.
        # Even a slow observed first frame can be downstream of that cut.
        maximum_pos = min(pos, max(3., first.v_length * FEET))
        setback = max(0., pos - maximum_pos)
        if setback:
            pos -= setback
            start_time -= setback / max(speed, 3.)
            input_pos_strategy = 'external_vehicle_upstream_buffer'
    pos = min(pos, float(lane_attrs['length']) - .15)
    length = max(2., first.v_length * FEET)
    width = max(.65, first.v_width * FEET)
    return dict(row, input_status='routed', sumo_id=f'p{period}_{int(first_raw.vehicle_id)}',
                source_kind=source_kind, observed_start_lane=observed_lane,
                observed_end_lane=last.sumo_lane, departure_edge=source, departure_lane=lane,
                depart_s=round(max(0., start_time), 1), depart_pos_m=pos,
                observed_entry_speed_mps=float(first.v_vel * FEET),
                depart_speed_rule='max' if speed > .5 else '0',
                input_pos_strategy=input_pos_strategy,
                arrival_pos_m=arrival, exit_at_external_edge=verified_exit, route=' '.join(route),
                length_m=length, width_m=width, observed_class=int(first.v_class))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run_period(output, road, data, period, seed):
    duration = WINDOW_SECONDS[period - 1]
    window = data.loc[data.tick.between(0, duration * 10 - 1)]
    first_tick = window.tick.min()
    ledger = pd.DataFrame(trip(road, group, period, first_tick) for _, group in window.groupby('vehicle_id'))
    routes = ET.Element('routes')
    routed = ledger.loc[ledger.input_status.eq('routed')].sort_values(['depart_s', 'sumo_id'])
    for row in routed.itertuples(index=False):
        # Match observed vehicle dimensions while keeping SUMO's default passenger behavior.
        ET.SubElement(routes, 'vType', id='type_' + row.sumo_id, length=f'{row.length_m:.3f}',
                      width=f'{row.width_m:.3f}', speedFactor='1')
    for row in routed.itertuples(index=False):
        params = {}
        if pd.notna(row.arrival_pos_m):
            params['arrivalPos'] = f'{row.arrival_pos_m:.3f}'
        node = ET.SubElement(routes, 'vehicle', id=row.sumo_id, type='type_' + row.sumo_id,
                             depart=f'{row.depart_s:.1f}', departLane=str(row.departure_lane),
                             departPos=f'{row.depart_pos_m:.3f}', departSpeed=row.depart_speed_rule,
                             **params)
        ET.SubElement(node, 'route', edges=row.route)
    save(routes, output / 'traffic.rou.xml')

    config = ET.Element('configuration')
    input_node = ET.SubElement(config, 'input')
    for key, path in [('net-file', NETWORK), ('route-files', output / 'traffic.rou.xml'),
                      ('additional-files', SIGNALS / f'period{period}.add.xml')]:
        ET.SubElement(input_node, key, value=os.path.relpath(path, output).replace(os.sep, '/'))
    clock = ET.SubElement(config, 'time')
    ET.SubElement(clock, 'step-length', value='0.1')
    ET.SubElement(clock, 'end', value=str(duration))
    export = ET.SubElement(config, 'output')
    for key, value in [('fcd-output', 'simulation.fcd.xml.gz'), ('device.fcd.period', '0.2'),
                       ('fcd-output.attributes', 'x,y,angle,speed,lane,pos'), ('tripinfo-output', 'tripinfo.xml'),
                       ('tripinfo-output.write-unfinished', 'true'),
                       ('collision-output', 'collisions.xml'), ('summary-output', 'simulation_summary.xml.gz'),
                       ('summary-output.period', '1')]:
        ET.SubElement(export, key, value=value)
    processing = ET.SubElement(config, 'processing')
    ET.SubElement(processing, 'time-to-teleport', value='-1')
    ET.SubElement(processing, 'collision.action', value='warn')
    ET.SubElement(ET.SubElement(config, 'random_number'), 'seed', value=str(seed))
    save(config, output / 'traffic.sumocfg')

    with (output / 'sumo.log').open('w', encoding='utf-8') as log:
        subprocess.run([str(SUMO), '-c', 'traffic.sumocfg', '--no-step-log', 'true',
                        '--duration-log.statistics', 'true'], cwd=output, stdout=log,
                       stderr=subprocess.STDOUT, check=True)
    tripinfo = {node.get('id'): node.attrib for node in ET.parse(output / 'tripinfo.xml').getroot()}
    ledger['actual_depart_s'] = ledger.sumo_id.map(lambda key: float(tripinfo.get(key, {}).get('depart', -1)))
    ledger['actual_arrival_s'] = ledger.sumo_id.map(lambda key: float(tripinfo.get(key, {}).get('arrival', -1)))
    ledger['depart_delay_s'] = ledger.actual_depart_s.sub(ledger.depart_s).where(ledger.actual_depart_s.ge(0))
    ledger.to_csv(output / 'vehicle_input_audit.csv', index=False)
    log = (output / 'sumo.log').read_text(encoding='utf-8', errors='replace')
    collision_events = ET.parse(output / 'collisions.xml').getroot().findall('collision')
    inserted = ledger.actual_depart_s.ge(0)
    collisions = [entry.attrib for entry in collision_events]
    teleports = len(re.findall(r'Warning: Teleporting vehicle', log))
    stats = {'period': period, 'recording': int(window.recording.iloc[0]), 'duration_s': duration,
             'observed': len(ledger), 'routed': len(routed), 'inserted': int(inserted.sum()),
             'arrived_by_window_end': int(ledger.actual_arrival_s.ge(0).sum()),
             'not_inserted_ids': ledger.loc[ledger.input_status.eq('routed') & ~inserted, 'sumo_id'].tolist(),
             'unrouted_ids': ledger.loc[ledger.input_status.ne('routed'), 'vehicle_id'].tolist(),
             'source_counts': dict(Counter(routed.source_kind)),
             'route_external_exit_count': int(routed.exit_at_external_edge.sum()),
             'insertion_delay_p95_s': float(ledger.depart_delay_s.quantile(.95)),
             'insertion_delay_max_s': float(ledger.depart_delay_s.max()),
             'vehicles_delayed_over_1_s': int(ledger.depart_delay_s.gt(1.0001).sum()),
             'insertion_by_edge': [
                 {'edge': edge, 'planned': len(group), 'inserted': int(group.actual_depart_s.ge(0).sum()),
                  'delay_p95_s': round(float(group.depart_delay_s.quantile(.95)), 3)}
                 for edge, group in ledger.loc[ledger.input_status.eq('routed')].groupby('departure_edge')],
             'collisions': collisions, 'teleport_log_events': teleports,
             'jam_teleport_enabled': False, 'seed': seed,
             'network_sha256': digest(NETWORK), 'signal_sha256': digest(SIGNALS / f'period{period}.add.xml')}
    (output / 'input_summary.json').write_text(json.dumps(stats, indent=2), encoding='utf-8')
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=OUTPUT)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--period', type=int, nargs='+', choices=(1, 2), default=[1, 2])
    args = parser.parse_args()
    road = Road(NETWORK)
    data = read_observations()
    for period in args.period:
        output = args.output.resolve() / f'period{period}'
        output.mkdir(parents=True, exist_ok=False)
        recording = sorted(data.recording.unique())[period - 1]
        result = run_period(output, road, data.loc[data.recording.eq(recording)], period, args.seed)
        print(f"Period {period}: {result['routed']}/{result['observed']} routed, "
              f"{result['inserted']} inserted, {len(result['collisions'])} collisions, "
              f"{result['teleport_log_events']} teleports", flush=True)


if __name__ == '__main__':
    main()
