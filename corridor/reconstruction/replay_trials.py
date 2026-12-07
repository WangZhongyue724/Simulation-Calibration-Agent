"""Run isolated corridor validation trials against identical observed demand."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import gzip
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from corridor.reconstruction.infer_signal import REFERENCE, road_links
from corridor.reconstruction.build_corridor import points
from corridor.reconstruction.fanout_guard import expand_routes, split_after_fanout
from corridor.reconstruction.traffic_replay import (
    BASE, FEET, NETWORK, OUTPUT, SIGNALS, SUMO, WINDOW_SECONDS, read_observations, save,
)


REVIEW = BASE / 'review/corridor_repair_20261130'
CLASSES = {1: 'motorcycle', 2: 'passenger', 3: 'truck'}


def extend_green_tail(program, rules, foes, clearance, movement, seconds):
    phases = list(program)[:-2]
    states = np.array([list(phase.get('state')) for phase in phases
                       for _ in range(round(float(phase.get('duration')) * 10))])
    proposed = states.copy()
    indices = [rule['index'] for rule in rules if rule['movement'] == movement]
    minimum_red = max(clearance['phase_clearance_s'][str(p)][1]
                      for p in clearance['movement_phase'][movement])
    active = np.isin(states, ['g', 'G', 's', 'y'])
    for index in indices:
        colors = states[:, index]
        transitions = np.flatnonzero(np.isin(colors[:-1], ['g', 'G']) & (colors[1:] == 'y')) + 1
        opposing = active[:, foes[index]].any(axis=1)
        for end in transitions:
            after = np.flatnonzero(colors[end:] != 'y')
            if not len(after):
                continue
            yellow_end = end + after[0]
            if seconds < 0:
                advance = min(round(-seconds * 10), yellow_end - end)
                start = end - advance
                if start < 0 or not np.all(colors[start:end] == colors[end-1]):
                    continue
                if opposing[start:end].any():
                    continue
                proposed[start:yellow_end-advance,index] = 'y'
                proposed[yellow_end-advance:yellow_end,index] = 'r'
                continue
            earliest = np.flatnonzero(opposing[yellow_end:])
            limit = earliest[0] if len(earliest) else len(colors) - yellow_end
            unused = limit-round(minimum_red*10)
            extra = min(round(seconds*10), unused)
            if extra <= 0 or opposing[end:yellow_end+extra].any():
                continue
            if not np.all(colors[yellow_end:yellow_end+extra] == 'r'):
                continue
            proposed[end:end+extra,index] = colors[end-1]
            proposed[end+extra:yellow_end+extra,index] = 'y'
    if np.array_equal(states, proposed):
        return
    boundaries = np.flatnonzero(np.r_[True,(proposed[1:] != proposed[:-1]).any(axis=1),True])
    for phase in phases:
        program.remove(phase)
    for position,(start,end) in enumerate(zip(boundaries,boundaries[1:])):
        program.insert(position,ET.Element('phase',duration=f'{(end-start)/10:.1f}',
                                           state=''.join(proposed[start])))


def configure_signals(path, period, specification, links):
    programs = ET.parse(SIGNALS / f'period{period}.add.xml').getroot()
    for program in programs:
        junction = program.get('id')
        right_on_red = set(specification.get('right_on_red_by_junction', {}).get(junction, []))
        if junction == 'J1' and specification.get('j1_right_on_red'):
            right_on_red.add('EN')
        if right_on_red:
            declared = json.loads(REFERENCE.read_text(encoding='utf-8'))['junctions'][junction]['right_turns']
            if not right_on_red.issubset(declared):
                raise ValueError(f'Non-right-turn stop-and-yield request at {junction}')
            allowed_lanes = specification.get('right_on_red_lanes_by_junction', {}).get(junction)
            turns = [r['index'] for r in links[junction][0]
                     if r['movement'] in right_on_red and (allowed_lanes is None or r['lane'] in allowed_lanes)]
            restrict = junction in specification.get('right_on_red_only_without_green_foes', [])
            eligible_states = specification.get('right_on_red_phase_states', {}).get(junction)
            foes = links[junction][1]
            for phase in list(program)[:-2]:
                if eligible_states is not None and phase.get('state') not in eligible_states:
                    continue
                state = list(phase.get('state'))
                if not any(lamp in 'Gg' for lamp in state) or 'y' in state:
                    continue
                for index in turns:
                    if (state[index] == 'r' and
                            not (restrict and any(state[i] in 'Ggs' for i in np.flatnonzero(foes[index])))):
                        state[index] = 's'
                phase.set('state', ''.join(state))
        extra_clearance = specification.get('j3_east_clearance_s', 0)
        if junction == 'J3' and extra_clearance:
            east_left = next(rule['index'] for rule in links[junction][0] if rule['movement'] == 'ES')
            for prior, phase in zip(list(program), list(program)[1:]):
                state = phase.get('state')
                if not any(lamp != 'r' for lamp in prior.get('state')) and state[east_left] == 'G':
                    duration = float(phase.get('duration'))
                    extra = min(extra_clearance, max(0, duration - 3.))
                    if extra:
                        prior.set('duration', f'{float(prior.get("duration")) + extra:.1f}')
                        phase.set('duration', f'{duration - extra:.1f}')
        left_delay = specification.get('j2_left_open_delay_s', 0)
        if junction == 'J2' and left_delay:
            left_links = [rule['index'] for rule in links[junction][0] if rule['movement'] == 'NE']
            previously_open = False
            for phase in list(program)[:-2]:
                state = list(phase.get('state'))
                is_open = any(state[index] in 'Gg' for index in left_links)
                if is_open and not previously_open:
                    duration = float(phase.get('duration'))
                    delay = min(left_delay, max(0, duration - .3))
                    if delay:
                        for index in left_links:
                            state[index] = 'r'
                        program.insert(list(program).index(phase), ET.Element(
                            'phase', state=''.join(state), duration=f'{delay:.1f}'))
                        phase.set('duration', f'{duration - delay:.1f}')
                previously_open = is_open
        local = specification.get('extend_green_tail', {}).get(junction)
        if local:
            references=json.loads(REFERENCE.read_text(encoding='utf-8'))['junctions']
            extend_green_tail(program, *links[junction], references[junction],
                              local['movement'], local['seconds'])
        transfer = specification.get('green_phase_transfer', {}).get(junction)
        if transfer:
            indices = [rule['index'] for rule in links[junction][0]
                       if rule['movement'] == transfer['movement']]
            phases = list(program)[:-2]
            boundary = transfer.get('boundary', 'closing')
            if boundary not in ('opening', 'closing'):
                raise ValueError(f'Invalid green window boundary: {boundary}')
            for i, phase in enumerate(phases):
                state = phase.get('state')
                if 'y' in state or not any(state[j] in 'Gg' for j in indices):
                    continue
                if boundary == 'opening':
                    if i == 0 or any(phases[i - 1].get('state')[j] in 'Gg' for j in indices):
                        continue
                    donor_phases = reversed(phases[:i])
                else:
                    if i + 1 >= len(phases) or not any(phases[i + 1].get('state')[j] == 'y' for j in indices):
                        continue
                    donor_phases = phases[i + 1:]
                # Move the boundary while preserving every intergreen duration.
                donor = next((item for item in donor_phases if 'G' in item.get('state')), None)
                if donor is None or 'y' in donor.get('state'):
                    continue
                duration = float(donor.get('duration'))
                seconds = transfer['seconds']
                if seconds <= 0 or duration - seconds < transfer['min_donor_green_s']:
                    continue
                phase.set('duration', f'{float(phase.get("duration")) + seconds:.1f}')
                donor.set('duration', f'{duration - seconds:.1f}')
        shift = specification.get('junction_shift_s', {}).get(junction, 0)
        if shift:
            # Keep the replay finite, including its terminal yellow/all-red.
            # Shift boundaries, repeating the nearest in-window state at an edge.
            phases = list(program)[:-2]
            states = [phase.get('state') for phase in phases
                      for _ in range(round(float(phase.get('duration')) * 10))]
            shift_ticks = round(shift * 10)
            indices = np.clip(np.arange(len(states)) - shift_ticks, 0, len(states) - 1)
            shifted = np.asarray(states)[indices]
            for phase in phases:
                program.remove(phase)
            starts = np.flatnonzero(np.r_[True, shifted[1:] != shifted[:-1]])
            for index, (start, end) in enumerate(zip(starts, np.r_[starts[1:], len(shifted)])):
                program.insert(index, ET.Element('phase', duration=f'{(end - start) / 10:.1f}',
                                                state=shifted[start]))
            program[-2].set('state', ''.join('y' if lamp in 'Ggy' else 'r' for lamp in shifted[-1]))
        matrix = np.array([list(phase.get('state')) for phase in program])
        foes = links[junction][1]
        for index in range(len(foes)):
            if ((matrix[:, index, None] == 'G') & (matrix[:, foes[index]] == 'G')).any():
                raise ValueError(f'{junction} contains a protected conflict')
            if ((matrix[:, index, None] == 'y') & np.isin(matrix[:, foes[index]], ['G', 'g', 's'])).any():
                raise ValueError(f'{junction} overlaps a yielding movement with conflicting yellow')
    save(programs, path)


def configure_network(path, specification):
    holdback = specification.get('gar_holdback_m')
    merge_turn = specification.get('gar_yield_before_turn')
    j4_yield = specification.get('j4_merge_priority')
    bay_speed = specification.get('bay_connector_speed_mps')
    j2_split_yield = specification.get('j2_split_yield')
    keep_clear_off = set(specification.get('keep_clear_off_via', []))
    restrict_internal = list(specification.get('restrict_internal_lanes', []))
    source_network = Path(specification.get('network_input', NETWORK))
    lane_guard = specification.get('lane_guard')
    if not (holdback or merge_turn or j4_yield or bay_speed or j2_split_yield is not None
            or keep_clear_off or restrict_internal or lane_guard):
        return source_network
    root = ET.parse(source_network).getroot()
    for lane_id in restrict_internal:
        lane_node = root.find(f".//lane[@id='{lane_id}']")
        if lane_node is None:
            raise ValueError(f'Unknown internal lane to restrict: {lane_id}')
        lane_node.set('allow', 'authority')
    for via in keep_clear_off:
        connection = root.find(f"./connection[@via='{via}']")
        if connection is None:
            raise ValueError(f'Unknown via connection: {via}')
        connection.set('keepClear', 'false')
    if j2_split_yield is not None:
        node = root.find("./junction[@id='N_LEFT_ENTRY']")
        requests = {int(request.get('index')): request for request in node.findall('request')}
        for actor, other, attribute in [(2, 3, 'foes'), (3, 2, 'foes'), (3, 2, 'response')]:
            value = list(requests[actor].get(attribute))
            value[-1 - other] = '1'
            requests[actor].set(attribute, ''.join(value))
        if j2_split_yield:
            branch = root.find(".//lane[@id=':N_LEFT_ENTRY_0_3']")
            branch.set('speed',str(j2_split_yield))
    if bay_speed:
        edge = root.find("./edge[@id=':C23_BAY_0']")
        for lane in edge.findall('lane'):
            lane.set('speed', str(bay_speed))
        if specification.get('bay_shared_fanout_conflicts'):
            node = root.find("./junction[@id='C23_BAY']")
            requests = node.findall('request')
            for actor, other in [(0, 1), (1, 0), (3, 4), (4, 3)]:
                for attribute in ('response', 'foes'):
                    value = list(requests[actor].get(attribute))
                    value[-1 - other] = '1'
                    requests[actor].set(attribute, ''.join(value))
    if j4_yield:
        node = root.find("./junction[@id='J4']")
        requests = {int(request.get('index')): request for request in node.findall('request')}
        for actor, other, attribute in [(4, 18, 'foes'), (4, 19, 'foes'), (18, 4, 'foes'),
                                        (19, 4, 'foes'), (4, 18, 'response'), (4, 19, 'response')]:
            value = list(requests[actor].get(attribute))
            value[-1 - other] = '1'
            requests[actor].set(attribute, ''.join(value))
    if lane_guard:
        split_after_fanout(root, lane_guard)
    if not (holdback or merge_turn):
        save(root, path)
        return path
    first = root.find(".//lane[@id=':GAR_3_0']")
    second = root.find(".//lane[@id=':GAR_12_0']")
    junction = root.find("./junction[@id=':GAR_12_0']")
    pre, post = points(first.get('shape')), points(second.get('shape'))
    if merge_turn:
        shape = np.vstack((pre, post[1:]))
        first.set('shape', ' '.join(f'{x:.3f},{y:.3f}' for x, y in shape))
        first.set('length', f'{np.linalg.norm(np.diff(shape, axis=0), axis=1).sum():.3f}')
        garage = root.find("./junction[@id='GAR']")
        garage.set('intLanes', garage.get('intLanes').replace(':GAR_12_0', ':GAR_3_0'))
        garage.find("./request[@index='3']").set('cont', '0')
        root.find("./connection[@from=':GAR_3']").attrib.pop('via')
        for tag in ("./connection[@from=':GAR_12']", "./edge[@id=':GAR_12']", "./junction[@id=':GAR_12_0']"):
            root.remove(root.find(tag))
        save(root, path)
        return path
    distance = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pre, axis=0), axis=1))]
    station = distance[-1] - holdback
    if not 0 < station < distance[-1]:
        raise ValueError('Garage waiting point must stay within its observed turn path')
    point = np.array([np.interp(station, distance, pre[:, axis]) for axis in (0, 1)])
    before = np.vstack([pre[distance < station], point])
    after = np.vstack([point, pre[distance > station], post[1:]])
    for lane, coordinates in ((first, before), (second, after)):
        lane.set('shape', ' '.join(f'{x:.3f},{y:.3f}' for x, y in coordinates))
        lane.set('length', f'{np.linalg.norm(np.diff(coordinates, axis=0), axis=1).sum():.3f}')
    junction.set('x', f'{point[0]:.3f}')
    junction.set('y', f'{point[1]:.3f}')
    save(root, path)
    return path


def configure_routes(path, source, specification, network, period):
    routes = ET.parse(source / 'traffic.rou.xml').getroot()
    ledger = pd.read_csv(source / 'vehicle_input_audit.csv').set_index('sumo_id')
    net = ET.parse(network).getroot()
    lengths = {lane.get('id'): float(lane.get('length')) for lane in net.findall('edge/lane')}
    last_depart = WINDOW_SECONDS[period - 1] - .1
    if specification.get('observed_classes'):
        for node in routes.findall('vType'):
            vehicle = node.get('id').removeprefix('type_')
            node.set('vClass', CLASSES[int(ledger.at[vehicle, 'observed_class'])])
    if 'speed_factor_deviation' in specification:
        for node in routes.findall('vType'):
            node.set('speedDev', str(specification['speed_factor_deviation']))
    passenger_behavior = specification.get('passenger_behavior',{})
    if set(passenger_behavior) - {'accel','decel','tau','sigma','speedFactor','lcSpeedGain','minGap','lcKeepRight'}:
        raise ValueError('Unsupported passenger sensitivity parameter')
    for node in routes.findall("vType[@vClass='passenger']"):
        for key,value in passenger_behavior.items():
            node.set(key,str(value))
    t_node = {node.get('id'): node for node in routes.findall('vType')}
    terminal_lane_edges = set(specification.get('observed_terminal_lanes',[]))
    terminal_incoming = specification.get('terminal_incoming_edges',{})
    terminal_lane_filter = specification.get('terminal_lane_filter',{})
    terminal_lane_remap = specification.get('terminal_lane_remap', {})
    internal_landing = {}
    if specification.get('observed_internal_landing'):
        for connection in net.findall('connection'):
            destination = connection.get('to')
            via_lane = connection.get('via')
            if via_lane and destination in terminal_lane_edges:
                internal_landing[via_lane] = f"{destination}_{connection.get('toLane')}"
    if terminal_lane_edges:
        for vehicle in routes.findall('vehicle'):
            row = ledger.loc[vehicle.get('id')]
            route = row.route.split()
            target = route[-1]
            lane = row.observed_end_lane
            if pd.notna(lane):
                lane = internal_landing.get(lane, lane)
            if target in terminal_lane_filter and lane not in terminal_lane_filter[target]:
                continue
            if target in terminal_incoming and (len(route) < 2 or route[-2] != terminal_incoming[target]):
                continue
            if target in terminal_lane_edges and pd.notna(lane) and lane.rsplit('_',1)[0] == target:
                selected = terminal_lane_remap.get(lane, lane)
                if selected.rsplit('_', 1)[0] != target or selected not in lengths:
                    raise ValueError(f'Invalid arrival lane mapping: {lane} -> {selected}')
                vehicle.set('arrivalLane', selected.rsplit('_', 1)[1])
    turn_rules = [*specification.get('junction_model_by_turn', []),
                  *specification.get('lane_change_by_turn', [])]
    for row in ledger.itertuples():
        route = row.route.split()
        pairs = set(zip(route, route[1:]))
        for rule in turn_rules:
            if tuple(rule['edges']) in pairs:
                for parameter, value in rule['parameters'].items():
                    t_node['type_' + row.Index].set(parameter, str(value))
    if specification.get('clear_vehicle_rear'):
        for node in routes.findall('vehicle'):
            row = ledger.loc[node.get('id')]
            if 'downstream_seed' not in row.source_kind:
                continue
            position = float(node.get('departPos'))
            clearance = row.length_m + .75
            if position < clearance:
                edge, lane_index = row.departure_edge, int(row.departure_lane)
                length = lengths[f'{edge}_{lane_index}']
                travel = clearance - position
                if clearance >= length - .2:
                    route = row.route.split()
                    if len(route) < 2:
                        continue
                    follow = net.find(f"./connection[@from='{edge}'][@to='{route[1]}'][@fromLane='{lane_index}']")
                    controlled_nodes = {j.get('id') for j in net.findall("./junction[@type='traffic_light']")}
                    previous = net.find(f"./edge[@id='{edge}']")
                    if follow is None or previous.get('to') in controlled_nodes:
                        continue
                    edge, lane_index = route[1], int(follow.get('toLane'))
                    junction_length = lengths.get(follow.get('via'), 0.)
                    clearance = max(.75, clearance - length - junction_length)
                    if clearance >= lengths[f'{edge}_{lane_index}'] - .2:
                        continue
                    travel = length - position + junction_length + clearance
                    node.find('route').set('edges', ' '.join(route[1:]))
                    node.set('departLane', str(lane_index))
                    ledger.at[node.get('id'), 'route'] = ' '.join(route[1:])
                    ledger.at[node.get('id'), 'departure_edge'] = edge
                    ledger.at[node.get('id'), 'departure_lane'] = lane_index
                delay = travel / max(row.observed_entry_speed_mps, 3.)
                node.set('departPos', f'{clearance:.3f}')
                node.set('depart', f'{min(float(node.get("depart")) + delay, last_depart):.1f}')
                ledger.at[node.get('id'), 'depart_pos_m'] = round(clearance, 3)
                ledger.at[node.get('id'), 'depart_s'] = float(node.get('depart'))
                ledger.at[node.get('id'), 'input_pos_strategy'] = 'entire_body_clear_of_upstream_junction'
        vehicles = routes.findall('vehicle')
        for node in vehicles:
            routes.remove(node)
        routes.extend(sorted(vehicles, key=lambda node: (float(node.get('depart')), node.get('id'))))
    replay_path = specification.get('arrival_replay_by_period',{}).get(str(period))
    if replay_path:
        replay = pd.read_csv(replay_path).set_index('vehicle_id')
        vehicles = routes.findall('vehicle')
        for node in vehicles:
            car_id = node.get('id')
            row = ledger.loc[car_id]
            if row.vehicle_id not in replay.index:
                continue
            arrival = replay.loc[row.vehicle_id]
            route = row.route.split()
            if arrival.edge not in route:
                continue
            route = route[route.index(arrival.edge):]
            position = min(row.length_m + .75, lengths[arrival.lane] - .2)
            departure = round(float(arrival.entry_s + position / max(arrival.speed_mps, 3.)),1)
            if departure > last_depart:
                continue
            lane = int(arrival.lane.rsplit('_',1)[1])
            node.set('depart', f'{departure:.1f}')
            node.set('departLane', str(lane))
            node.set('departPos', f'{position:.3f}')
            node.find('route').set('edges', ' '.join(route))
            ledger.loc[car_id,['route','departure_edge','departure_lane','depart_s','depart_pos_m',
                               'input_pos_strategy']] = [' '.join(route),arrival.edge,lane,departure,position,
                                                         'diagnostic_boundary_arrival']
        for node in vehicles:
            routes.remove(node)
        routes.extend(sorted(vehicles,key=lambda node:(float(node.get('depart')),node.get('id'))))
    if specification.get('use_observed_entry_speed') or specification.get('cap_observed_entry_speed'):
        bounded = specification.get('cap_observed_entry_speed')
        caps = {}
        sources = set(specification.get('entry_speed_sources', []))
        limits = {lane.get('id'): float(lane.get('speed')) for lane in net.findall('edge/lane')}
        permitted = None
        if specification.get('observed_entry_speed_protected_only'):
            programs = ET.parse(path.parent / f'period{period}.add.xml').getroot()
            protected = {(program.get('id'), i) for program in programs for phase in program
                         for i, lamp in enumerate(phase.get('state')) if lamp == 'G'}
            permitted = {(link.get('from'), link.get('fromLane'), link.get('to'))
                         for link in net.findall('connection')
                         if link.get('tl') is None
                         or (link.get('tl'), int(link.get('linkIndex'))) in protected}
        for vehicle in routes.findall('vehicle'):
            key = vehicle.get('id')
            row = ledger.loc[key]
            if sources and row.source_kind not in sources:
                continue
            lane = f'{row.departure_edge}_{int(row.departure_lane)}'
            if (row.observed_start_lane != lane
                    or row.input_pos_strategy != 'observed_projection_or_internal_back_projection'):
                continue
            next_edge = row.route.split()[1:2]
            if permitted is not None and next_edge and (row.departure_edge, str(int(row.departure_lane)),
                                                         next_edge[0]) not in permitted:
                continue
            speed = row.observed_entry_speed_mps
            if np.isfinite(speed) and 0 <= speed < limits[lane]:
                if bounded:
                    if speed <= .5:
                        vehicle.set('departSpeed', '0')
                        ledger.at[key, 'depart_speed_rule'] = '0'
                    else:
                        vehicle.set('departSpeed', 'max')
                        caps[key] = [vehicle.get('type'), round(float(speed), 3)]
                        ledger.at[key, 'depart_speed_rule'] = 'max_with_observed_cap'
                else:
                    value = f'{speed:.3f}'
                    vehicle.set('departSpeed', value)
                    ledger.at[key, 'depart_speed_rule'] = value
        if bounded:
            types = [vehicle.get('type') for vehicle in routes.findall('vehicle')]
            if len(set(types)) != len(types):
                raise ValueError('Temporary entry speed caps require vehicle-specific types')
            (path.parent / 'entry_speed_caps.json').write_text(json.dumps(caps), encoding='utf-8')
    if specification.get('lane_guard'):
        expand_routes(routes, ledger, specification['lane_guard'])
    save(routes, path)
    return ledger.reset_index()


def run_period(name, specification, period, seed=42):
    output = REVIEW / 'trials' / name / f'seed{seed}' / f'period{period}'
    output.mkdir(parents=True, exist_ok=False)
    original = OUTPUT / f'period{period}'
    links, _ = road_links(NETWORK)
    network = configure_network(output / 'corridor.net.xml', specification)
    if specification.get('j4_merge_priority'):
        rules, foes = links['J4']
        foes[[4, 4, 18, 19], [18, 19, 4, 4]] = True
    configure_signals(output / f'period{period}.add.xml', period, specification, links)
    ledger = configure_routes(output / 'traffic.rou.xml', original, specification, network, period)
    cfg = ET.parse(original / 'traffic.sumocfg').getroot()
    cfg.find('input/net-file').set('value', os.path.relpath(network, output).replace(os.sep, '/'))
    cfg.find('input/additional-files').set('value', f'period{period}.add.xml')
    cfg.find('random_number/seed').set('value', str(seed))
    ET.SubElement(cfg.find('processing'), 'collision.check-junctions', value='true')
    save(cfg, output / 'traffic.sumocfg')
    command = [str(SUMO), '-c', 'traffic.sumocfg', '--no-step-log', 'true']
    guard = specification.get('lane_guard', {})
    settings = {'lane_guard': guard}
    if specification.get('cap_observed_entry_speed'):
        settings['entry_speed_caps'] = json.loads((output / 'entry_speed_caps.json').read_text(encoding='utf-8'))
    if guard.get('dynamic_conflict') or 'entry_speed_caps' in settings:
        (output / 'runtime_settings.json').write_text(json.dumps(settings), encoding='utf-8')
        guard_script = Path(__file__).with_name('fanout_guard.py').resolve()
        command = [sys.executable, str(guard_script), str(SUMO), 'traffic.sumocfg', 'runtime_settings.json']
    with (output / 'sumo.log').open('w', encoding='utf-8') as log:
        subprocess.run(command, cwd=output, stdout=log, stderr=subprocess.STDOUT, check=True)
    info = {x.get('id'): x.attrib for x in ET.parse(output / 'tripinfo.xml').getroot()}
    ledger['actual_depart_s'] = ledger.sumo_id.map(lambda key: float(info.get(key, {}).get('depart', -1)))
    ledger['actual_arrival_s'] = ledger.sumo_id.map(lambda key: float(info.get(key, {}).get('arrival', -1)))
    ledger['depart_delay_s'] = ledger.actual_depart_s.sub(ledger.depart_s).where(ledger.actual_depart_s.ge(0))
    ledger.to_csv(output / 'vehicle_input_audit.csv', index=False)
    (output / 'trial.json').write_text(json.dumps({'name': name, 'settings': specification,
                                                   'seed': seed, 'period': period}, indent=2), encoding='utf-8')
    return output


def episode(obs):
    time = obs.groupby('vehicle_id').tick.agg(['min', 'max'])
    return time


def prepare_reference(period, observations=None):
    duration = WINDOW_SECONDS[period - 1]
    if observations is None:
        observations = read_observations()
    epoch = sorted(observations.recording.unique())[period - 1]
    obs = observations.loc[observations.recording.eq(epoch) & observations.tick.between(0, duration * 10 - 1)
                           & observations.tick.mod(2).eq(0),
                           ['tick', 'vehicle_id', 'sumo_edge', 'sumo_lane', 'v_vel']].copy()
    obs['speed'] = obs.v_vel.mul(FEET)
    source = pd.read_csv(SIGNALS / 'crossing_signal_audit.csv')
    source = source.loc[source.recording.eq(epoch)].rename(columns={'local_s': 'observed_s'}).copy()
    source['observed_s'] -= 8 * 3600 + (28 if period == 1 else 45) * 60
    source = source.loc[source.observed_s.between(0, duration, inclusive='left')]
    return obs, source


def get_fcd(path, via):
    rows = []
    crossings = {}
    via_rules = {lane: (r['junction'], r['movement']) for lane, r in via.items()}
    with gzip.open(path, 'rb') as stream:
        for _, node in ET.iterparse(stream, events=('end',)):
            if node.tag != 'timestep':
                continue
            tick = round(float(node.get('time')) * 10)
            for vehicle in node:
                vid = int(vehicle.get('id').split('_', 1)[1])
                lane = vehicle.get('lane')
                rows.append((vid, tick, lane, float(vehicle.get('speed'))))
                if lane in via_rules:
                    crossings.setdefault((vid, *via_rules[lane]), tick / 10)
            node.clear()
    sim = pd.DataFrame(rows, columns=['vehicle_id', 'tick', 'sumo_lane', 'speed'])
    sim['sumo_edge'] = sim.sumo_lane.str.rsplit('_', n=1).str[0]
    cross = pd.DataFrame([(*key, time) for key, time in crossings.items()],
                         columns=['vehicle_id', 'junction', 'movement', 'simulated_s'])
    return sim, cross


def evaluate(path, period, reference):
    obs, observed_crossings = reference
    links, via = road_links(NETWORK)
    sim, simulated_crossings = get_fcd(path / 'simulation.fcd.xml.gz', via)
    trial_file = path / 'trial.json'
    settings = json.loads(trial_file.read_text(encoding='utf-8')).get('settings', {}) if trial_file.exists() else {}
    lane_guard = settings.get('lane_guard')
    if lane_guard:
        sim['sumo_edge'] = sim.sumo_edge.replace({lane_guard['guard_edge']: lane_guard['edge']})
    ticks = range(0, WINDOW_SECONDS[period - 1] * 10, 2)
    matched = observed_crossings.merge(simulated_crossings, how='left',
                                       on=['vehicle_id', 'junction', 'movement'])
    matched['cross_error_s'] = matched.simulated_s - matched.observed_s
    matched['absolute_error_s'] = matched.cross_error_s.abs()
    matched.to_csv(path / 'paired_stopline_crossings.csv', index=False)
    matrix = matched.groupby(['junction', 'movement'])
    movement = matrix.cross_error_s.agg(observed='size', paired='count', median_s='median')
    movement['mae_s'] = matrix.absolute_error_s.mean()
    movement['p95_s'] = matrix.absolute_error_s.quantile(.95)
    movement['early_60'] = matrix.cross_error_s.agg(lambda x: int(x.le(-60).sum()))
    movement['late_60'] = matrix.cross_error_s.agg(lambda x: int(x.ge(60).sum()))
    movement.to_csv(path / 'movement_metrics.csv')
    exposure = episode(obs)
    points = sim.join(exposure, on='vehicle_id')
    common = points.tick.between(points['min'], points['max'])
    simultaneous = obs[['vehicle_id', 'tick']].merge(sim[['vehicle_id', 'tick']], how='outer',
                                                      indicator=True, on=['vehicle_id', 'tick'])
    frames = pd.DataFrame(index=ticks)
    frames.index.name = 'tick'
    frames['observed'] = obs.groupby('tick').size()
    frames['sim_all'] = sim.groupby('tick').size()
    frames['sim_within_observed_lifetime'] = points.loc[common].groupby('tick').size()
    frames['sim_only_before_first'] = points.loc[points.tick.lt(points['min'])].groupby('tick').size()
    frames['sim_only_after_last'] = points.loc[points.tick.gt(points['max'])].groupby('tick').size()
    frames['matched_same_time'] = simultaneous.loc[simultaneous._merge.eq('both')].groupby('tick').size()
    frames = frames.fillna(0)
    frames.to_csv(path / 'presence_timeseries.csv')
    queue_rows = []
    for j, movements in links.items():
        for edge in sorted({rule['src'] for rule in movements[0]}):
            series = [frame.loc[frame.sumo_edge.eq(edge) & frame.speed.lt(.5)].groupby('tick')
                      .size().reindex(ticks, fill_value=0) for frame in (obs, sim, points.loc[common])]
            queue_rows.append({'junction': j, 'approach_edge': edge,
                               'observed_stop_p95': float(series[0].quantile(.95)),
                               'sim_stop_p95': float(series[1].quantile(.95)),
                               'sim_observed_lifetime_stop_p95': float(series[2].quantile(.95)),
                               'stop_count_mae': float(series[1].sub(series[0]).abs().mean()),
                               'observed_lifetime_stop_count_mae': float(series[2].sub(series[0]).abs().mean())})
    pd.DataFrame(queue_rows).to_csv(path / 'queues.csv', index=False)
    ledger = pd.read_csv(path / 'vehicle_input_audit.csv')
    log = (path / 'sumo.log').read_text(encoding='utf-8', errors='replace')
    safety = {'inserted': int(ledger.actual_depart_s.ge(0).sum()), 'demand': len(ledger),
              'completed': int(ledger.actual_arrival_s.ge(0).sum()),
              'collisions': len(ET.parse(path / 'collisions.xml').getroot().findall('collision')),
              'teleports': len(re.findall(r'Warning: Teleporting vehicle', log)),
              'sumo_errors': sum(line.startswith('Error:') for line in log.splitlines())}
    ramp = ledger.loc[ledger.departure_edge.eq('J1_E_in'), 'depart_delay_s']
    metrics = {'period': period, 'safety': safety, 'j1_ramp_depart_delay_p95_s': float(ramp.quantile(.95)),
               'j1_ramp_depart_delay_max_s': float(ramp.max()),
               'presence_mean': frames.mean().to_dict(),
               'presence_absolute_error': {
                   'all': float(frames.sim_all.sub(frames.observed).abs().mean()),
                   'within_observed_lifetime': float(frames.sim_within_observed_lifetime.sub(frames.observed).abs().mean())},
               'crossings': matched.groupby('junction').absolute_error_s.agg(
                   observed='size', paired='count', mae_s='mean').to_dict(orient='index')}
    (path / 'evaluation.json').write_text(json.dumps(metrics, indent=2, allow_nan=False), encoding='utf-8')
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path)
    parser.add_argument('--name', nargs='+')
    parser.add_argument('--seed', type=int, nargs='+', default=[42])
    parser.add_argument('--jobs', type=int, default=2)
    args = parser.parse_args()
    config = json.loads(args.config.read_text('utf-8'))
    observations = read_observations()
    reference = {period: prepare_reference(period, observations) for period in (1, 2)}
    tasks = [(name, config[name], period, seed) for name in (args.name or list(config))
             for seed in args.seed for period in (1, 2)]
    def process(task):
        name, _, period, seed = task
        path = run_period(*task)
        stats = evaluate(path, period, reference[period])
        print(name, seed, period, json.dumps(stats), flush=True)
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        list(pool.map(process, tasks))


if __name__ == '__main__':
    main()
