"""Build and run the four-approach observed-demand scenario for J2."""
import argparse
from collections import Counter
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from initialize_observed import ROOT, core, simulate_aligned

SCENARIO = ROOT / 'outputs/archive/south_only/sim/signal_versions/after_signal_change'
OUTPUT = ROOT / 'outputs/experiments/four_approaches/sim'
MINUS30_OUTPUT = ROOT / 'outputs/experiments/four_approaches_rsm_minus30/sim'
ENTRY = {
    'S': ('y', 35, 1, 4, 25),
    'N': ('y', 280, -1, -25, -11),
    'W': ('x', -25, 1, 112, 128),
    'E': ('x', 22, -1, 129, 145),
}
EXIT = {
    'N': ('y', 165, 1, -1, 15),
    'S': ('y', 100, -1, -17, 5),
    'W': ('x', -25, -1, 125, 145),
    'E': ('x', 20, 1, 110, 130),
}
INBOUND = {'N': 'N_top N_mid N_in', 'W': 'W_in', 'E': 'E_in'}
OUTBOUND = {'N': 'J2_N_out N_out', 'S': 'J2_S_out', 'W': 'J2_W_out', 'E': 'J2_E_out'}
DESTINATIONS = {'N': 'SEW', 'W': 'ENS', 'E': 'WSN'}
MOVEMENTS = {1: '直行', 2: '左转', 3: '右转'}
OBS_COLUMNS = ['trajectory', 'global_time', 'x', 'y', 'v_vel', 'v_length', 'v_width', 'heading']


def first_inside(row, approach):
    axis, gate, sign, low, high = ENTRY[approach]
    other = 'x' if axis == 'y' else 'y'
    # Accept a first sighting on the approach side of the junction. The east
    # right-turn channel is visible as far in as x=10 on the observed alignment.
    inner = {'N': 147.4, 'W': -10, 'E': 10}[approach]
    if approach == 'N':
        high = -0.5  # North lanes widen and shift east toward the junction.
    return (0 <= sign * (row[axis] - gate) <= sign * (inner - gate)
            and low <= row[other] <= high)


def select(g, approach, j2):
    movements = set(j2.movement)
    if len(movements) != 1 or not movements <= MOVEMENTS.keys():
        return 'missing_or_conflicting_J2_movement'
    movement = movements.pop()
    destination = DESTINATIONS[approach][movement - 1]
    exit_events = core.crossings(g, *EXIT[destination])
    if exit_events and exit_events[-1][0] < core.T0:
        return None

    entries = core.crossings(g, *ENTRY[approach])
    if entries:
        crossing, start, _ = entries[0]
        event_time = crossing
        input_index = start + 1
        source = 'boundary_crossing'
    elif first_inside(g.iloc[0], approach):
        crossing = None
        start = input_index = 0
        event_time = g.global_time.iloc[0]
        source = 'first_observed_inside'
    else:
        return 'no_boundary_crossing_or_supported_first_position'
    if event_time >= core.T1:
        return None

    exit_event = next((event for event in exit_events if event[0] > event_time), None)
    if exit_event is None:
        return 'no_observed_exit_consistent_with_J2_movement'
    exit_time, end, _ = exit_event
    if exit_time < core.T0:
        return None
    initial = event_time < core.T0
    if initial:
        exact = np.flatnonzero(g.global_time.to_numpy() == core.T0)
        if len(exact) != 1:
            return 'missing_exact_initial_sample'
        input_index = int(exact[0])
        source = 'initial_snapshot'

    segment = g.iloc[start:end + 2]
    delta = np.diff(segment.global_time.to_numpy())
    displacement = np.hypot(np.diff(segment.x), np.diff(segment.y))
    if (np.any(delta != 100) or np.any(np.diff(segment.frame_id) != 1)
            or np.any(displacement > 3.5)):
        return 'gap_or_position_jump_between_input_and_exit'
    row = g.iloc[input_index]
    ident = f'S1-{int(row.vehicle_id)}'
    outbound = OUTBOUND[destination]
    if destination == 'N' and int(row.d_zone) == 204:
        outbound = 'J2_N_out G_out'
    record = {
        'trajectory': ident,
        'vehicle_id': int(row.vehicle_id),
        'approach': approach,
        'exit_side': destination,
        'movement': MOVEMENTS[movement],
        'entry_time_s': None if crossing is None else (crossing - core.T0) / 1000,
        'exit_time_s': (exit_time - core.T0) / 1000,
        'initial_at_083000': initial,
        'input_source': source,
        'length_m': float(row.v_length * .3048),
        'width_m': float(row.v_width * .3048),
        'sumo_vclass': {1: 'motorcycle', 2: 'passenger', 3: 'truck'}[int(row.v_class)],
    }
    samples = g.iloc[start if initial else input_index:end + 1].copy()
    samples['heading'] = core.observed_heading(g).loc[samples.index]
    samples['trajectory'] = ident
    return record, samples[OBS_COLUMNS], f'{INBOUND[approach]} {outbound}'


def write_shifted_signal(network, output, clock_offset):
    timeline = pd.read_csv(SCENARIO / 'inferred_tls_timeline.csv')
    shift = clock_offset + 28
    timeline['start_s'] = (timeline.start_s + shift).clip(lower=0)
    timeline['end_s'] += shift
    timeline = timeline[timeline.end_s > timeline.start_s].copy()
    if timeline.iloc[-1].state != 'r' * 20:
        raise ValueError('The candidate timeline must terminate in all-red')
    timeline.loc[timeline.index[-1], 'end_s'] = 900
    if timeline.start_s.iloc[0] != 0 or not np.allclose(timeline.start_s.iloc[1:], timeline.end_s.iloc[:-1]):
        raise ValueError('Shifted signal timeline has a gap')
    tls = network.find("./tlLogic[@id='J2']")
    tls.set('programID', 'RSM_MINUS30_UNVERIFIED')
    for phase in list(tls):
        tls.remove(phase)
    for row in timeline.itertuples():
        ET.SubElement(tls, 'phase', duration=f'{row.end_s-row.start_s:.7f}', state=row.state)
    ET.indent(network, space='  ')
    ET.ElementTree(network).write(output / 'diagnostic.net.xml', encoding='utf-8', xml_declaration=True)
    timeline.to_csv(output / 'candidate_tls_timeline.csv', index=False, float_format='%.7f')


def prepare(output, clock_offset=-28):
    output.mkdir(parents=True, exist_ok=True)
    south = pd.read_csv(SCENARIO / 'complete_cohort.csv')
    south['approach'] = 'S'
    south['input_source'] = np.where(south.initial_at_083000, 'initial_snapshot', 'boundary_crossing')
    records = south.to_dict('records')
    samples = [pd.read_csv(SCENARIO / 'observed_trajectories.csv')]
    exclusions = pd.read_csv(ROOT / 'outputs/archive/south_only/sim/excluded_candidates.csv')
    exclusions['approach'] = 'S'
    excluded = exclusions[['trajectory', 'approach', 'reason']].to_dict('records')
    routes = ET.parse(SCENARIO / 'complete_cohort.rou.xml').getroot()
    type_attributes = routes.find('vType').attrib.copy()
    south_ids = set(south.vehicle_id)
    data = core.get_data()
    for vehicle_id, g in data.groupby('vehicle_id'):
        if vehicle_id in south_ids:
            continue
        g = g.sort_values('global_time')
        if g.global_time.iloc[0] >= core.T1 or g.global_time.iloc[-1] < core.T0:
            continue
        j2 = g[g.int_id == 2]
        if j2.empty:
            continue
        origin = g.o_zone.iloc[0]
        approach = {111: 'W', 103: 'E'}.get(origin)
        if approach is None and j2.direction.iloc[0] == 4:
            approach = 'N'
        if approach is None:
            continue
        if origin == 104:
            result = 'garage_origin_outside_four_approach_scope'
        else:
            result = select(g, approach, j2)
        if result is None:
            continue
        if isinstance(result, str):
            excluded.append({'trajectory': f'S1-{vehicle_id}', 'approach': approach, 'reason': result})
            continue
        record, observed, edges = result
        ident = record['trajectory']
        ET.SubElement(routes, 'vType', {
            **type_attributes, 'id': f'type_{ident}', 'vClass': record['sumo_vclass'],
            'length': str(record['length_m']), 'width': str(record['width_m']),
        })
        ET.SubElement(routes, 'route', {'id': f'route_{ident}', 'edges': edges})
        records.append(record)
        samples.append(observed)

    cohort = pd.DataFrame(records)
    cohort = cohort[['trajectory', 'vehicle_id', 'approach', 'exit_side', 'movement',
                     'entry_time_s', 'exit_time_s', 'initial_at_083000', 'input_source',
                     'length_m', 'width_m', 'sumo_vclass']]
    if cohort.trajectory.duplicated().any() or set(cohort.approach) != set(ENTRY):
        raise ValueError('Expected a unique observed cohort with vehicles from all four approaches')
    for name in ('diagnostic.net.xml', 'comparison.sumocfg'):
        shutil.copyfile(SCENARIO / name, output / name)
    network = ET.parse(output / 'diagnostic.net.xml').getroot()
    if clock_offset != -28:
        write_shifted_signal(network, output, clock_offset)
    connections = {(c.get('from'), c.get('to')) for c in network.findall('connection')}
    for route in routes.findall('route'):
        edges = route.get('edges').split()
        if any(pair not in connections for pair in zip(edges, edges[1:])):
            raise ValueError(f'Route is disconnected: {route.attrib}')
    routes[:] = sorted(routes, key=lambda element: element.tag != 'vType')
    ET.indent(routes, space='  ')
    ET.ElementTree(routes).write(output / 'complete_cohort.rou.xml', encoding='utf-8', xml_declaration=True)
    cohort.to_csv(output / 'complete_cohort.csv', index=False, encoding='utf-8-sig')
    pd.concat(samples).sort_values(['global_time', 'trajectory']).to_csv(
        output / 'observed_trajectories.csv', index=False, float_format='%.8f', encoding='utf-8-sig')
    core.dump_csv('excluded_candidates.csv', excluded, output)
    manifest = {
        'selected_vehicles': len(cohort),
        'by_approach': dict(Counter(cohort.approach)),
        'by_input_source': {
            side: dict(Counter(cohort.loc[cohort.approach == side, 'input_source']))
            for side in ENTRY
        },
        'window': '2005-06-16 08:30:00 <= input event < 08:35:00 America/Los_Angeles, plus initial snapshot',
        'simulation_time_origin_unix_ms': core.T0,
        'coordinate_system': 'Historical SUMO network coordinates, metres',
        'gates': {side: {'entry': ENTRY[side], 'exit': EXIT[side]} for side in ENTRY},
        'legacy_south_exit_gates': core.GATES,
        'gate_fields': ['axis', 'coordinate_m', 'travel_sign', 'lateral_min_m', 'lateral_max_m'],
        'signal': '100-second RSM-constrained diagnostic candidate',
        'controller_to_trajectory_clock_s': clock_offset,
        'source_sha256': {
            str(path.relative_to(ROOT)): core.sha(path)
            for path in (ROOT / 'data/raw/trajectories.csv', SCENARIO / 'diagnostic.net.xml',
                         ROOT / 'configs/network/coordinate_transform.json',
                         SCENARIO / 'complete_cohort.csv', SCENARIO / 'observed_trajectories.csv',
                         SCENARIO / 'complete_cohort.rou.xml')
        },
    }
    (output / 'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    print(f'Prepared {len(cohort)} vehicles: {manifest["by_input_source"]}', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--clock-offset', type=int, choices=(-28, -30), default=-28)
    parser.add_argument('--stage', choices=('prepare', 'simulate', 'all'), default='all')
    args = parser.parse_args()
    output = args.output or (MINUS30_OUTPUT if args.clock_offset == -30 else OUTPUT)
    if args.stage in ('prepare', 'all'):
        prepare(output, args.clock_offset)
    if args.stage in ('simulate', 'all'):
        simulate_aligned(signal_mode='absolute_timeline', directory=output, require_complete=False)
