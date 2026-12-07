"""Reserve a short lane-change clearance distance after a diverging connector."""

from copy import deepcopy
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np


def split_after_fanout(root, rule):
    from corridor.reconstruction.build_corridor import format_shape, points

    edge_id, guard_id, length = rule['edge'], rule['guard_edge'], float(rule['length_m'])
    edge = root.find(f"./edge[@id='{edge_id}']")
    if edge is None or root.find(f"./edge[@id='{guard_id}']") is not None:
        raise ValueError('Guard requires an existing approach and a new guard edge ID')

    guard = deepcopy(edge)
    node_id = guard_id + '_end'
    edge.set('from', node_id)
    guard.attrib.update(id=guard_id, to=node_id)
    edge.attrib.pop('shape', None)
    guard.attrib.pop('shape', None)
    positions = []
    for before, after in zip(guard.findall('lane'), edge.findall('lane'), strict=True):
        index = after.get('index')
        total = float(after.get('length'))
        if not 0 < length < total:
            raise ValueError('Guard length must fit inside all approach lanes')
        shape = points(after.get('shape'))
        arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(shape, axis=0), axis=1))]
        distance = arc[-1] * length / total
        point = [np.interp(distance, arc, shape[:, dim]) for dim in range(shape.shape[1])]
        positions.append(point)
        before.attrib.update(id=f'{guard_id}_{index}', length=str(length),
                             shape=format_shape(np.vstack([shape[arc < distance], point])))
        after.attrib.update(length=f'{total-length:.3f}',
                            shape=format_shape(np.vstack([point, shape[arc > distance]])))
        if int(index) == rule.get('from_lane') and not rule.get('dynamic_conflict'):
            before.set(rule['attribute'], 'authority')
    root.insert(list(root).index(edge), guard)
    position = np.mean(positions, axis=0)
    junction = ET.Element('junction', id=node_id, type='unregulated',
                          x=f'{position[0]:.3f}', y=f'{position[1]:.3f}', intLanes='',
                          incLanes=' '.join(lane.get('id') for lane in guard.findall('lane')),
                          shape=format_shape(np.asarray(positions)))
    root.insert(list(root).index(root.find('junction')), junction)
    for connection in root.findall(f"./connection[@to='{edge_id}']"):
        connection.set('to', guard_id)
    for lane in guard.findall('lane'):
        index = lane.get('index')
        ET.SubElement(root, 'connection', {'from': guard_id, 'to': edge_id,
                      'fromLane': index, 'toLane': index, 'dir': 's', 'state': 'M'})


def expand_routes(routes, ledger, rule):
    edge_id, guard_id, length = rule['edge'], rule['guard_edge'], float(rule['length_m'])
    for vehicle in routes.findall('vehicle'):
        route = vehicle.find('route')
        edges = route.get('edges').split()
        if edge_id not in edges:
            continue
        start = edges[0] == edge_id
        position = float(vehicle.get('departPos')) if start else 0.
        starts_after_guard = start and position >= length
        if starts_after_guard:
            position -= length
            vehicle.set('departPos', f'{position:.3f}')
            ledger.at[vehicle.get('id'), 'depart_pos_m'] = position
        expanded = []
        for index, edge in enumerate(edges):
            if edge == edge_id and (index != 0 or not starts_after_guard):
                expanded.append(guard_id)
            expanded.append(edge)
        route.set('edges', ' '.join(expanded))
        ledger.loc[vehicle.get('id'), ['departure_edge', 'route']] = expanded[0], route.get('edges')


def run_dynamic_guard(sumo, config, rule, entry_caps=None):
    """Run local lane restrictions and temporary insertion speed caps."""
    sumo = Path(sumo)
    sys.path.insert(0, str(sumo.parent.parent / 'tools'))
    import traci

    conflicts = rule.get('dynamic_conflict')
    if conflicts:
        guard = f"{rule['guard_edge']}_{rule['from_lane']}"
        direction = {'changeRight': -1, 'changeLeft': 1}[rule['attribute']]
    traci.start([str(sumo), '-c', config, '--no-step-log', 'true'])
    end = float(ET.parse(config).find('time/end').get('value'))
    active, ticks = False, 0
    pending, applied = {}, {}
    try:
        for vehicle, (type_id, cap) in (entry_caps or {}).items():
            original = traci.vehicletype.getMaxSpeed(type_id)
            traci.vehicletype.setMaxSpeed(type_id, min(cap, original))
            pending[vehicle] = type_id, original, cap
        while traci.simulation.getTime() < end:
            blocked = bool(conflicts) and any(traci.lane.getLastStepVehicleNumber(lane)
                                               for lane in conflicts['lanes'])
            if blocked != active:
                classes = ['authority'] if blocked else conflicts['restore_classes']
                traci.lane.setChangePermissions(guard, classes, direction)
                active = blocked
            ticks += blocked
            traci.simulationStep()
            if pending:
                for vehicle in traci.simulation.getDepartedIDList():
                    if vehicle in pending:
                        type_id, original, cap = pending.pop(vehicle)
                        applied[vehicle] = {'cap_mps': cap, 'actual_mps': traci.vehicle.getSpeed(vehicle)}
                        traci.vehicletype.setMaxSpeed(type_id, original)
    finally:
        traci.close()
    if conflicts:
        Path('fanout_guard_runtime.json').write_text(json.dumps({'blocked_ticks': ticks}), encoding='utf-8')
    if entry_caps is not None:
        Path('entry_speed_runtime.json').write_text(json.dumps({
            'applied': applied, 'uninserted': sorted(pending),
        }), encoding='utf-8')


if __name__ == '__main__':
    executable, config_file, settings_file = sys.argv[1:]
    settings = json.loads(Path(settings_file).read_text(encoding='utf-8'))
    run_dynamic_guard(executable, config_file, settings.get('lane_guard', settings),
                      settings.get('entry_speed_caps'))
