"""Read-only SUMO insertion and safety evidence."""

from collections import defaultdict
from pathlib import Path
import re
import xml.etree.ElementTree as ET


def trip_records(path):
    if path is None:
        return {}
    result = {}
    for row in ET.parse(path).getroot().findall('tripinfo'):
        ident = row.attrib['id']
        if ident in result:
            raise ValueError(f'Duplicate trip record for {ident}')
        result[ident] = row.attrib
    return result


def event(time, ids, source):
    return dict(time_s=float(time) if time is not None else None,
                vehicle_ids=sorted(set(filter(None, ids))), source=source)


def log_events(path):
    result = defaultdict(list)
    patterns = {'collision':r'\bcollision (?:with|between|at)\b',
                'teleport':r'\b(?:starting teleport|teleporting vehicle)\b'}
    if path is None:
        return result
    for line in Path(path).read_text(encoding='utf-8', errors='replace').splitlines():
        tokens = re.findall(r"""(?:vehicle\s+|with\s+|between\s+)['"]([^'"]+)['"]""", line, re.I)
        time = re.search(r'\btime\s*[=:]\s*(-?\d+(?:\.\d+)?)', line, re.I)
        # SUMO sometimes emits "Teleporting vehicle ...; collision with ..." on one line.
        for kind, pattern in patterns.items():
            if re.search(pattern, line, re.I):
                ids = tokens[:1] if kind == 'teleport' else tokens
                result[kind].append(event(time.group(1) if time else None, ids, 'sumo_log'))
    return result


def combine_xml_log(primary, logged):
    result = list(primary)
    for item in logged:
        ids = set(item['vehicle_ids'])
        if any(r == item or (r['time_s'] is not None and item['time_s'] is not None and
                             abs(r['time_s']-item['time_s']) < 1e-6 and ids and
                             ids <= set(r['vehicle_ids'])) for r in result):
            continue
        result.append(item)
    return result


def safety_evidence(data):
    checks = data.get('checks') or {}
    logged = log_events(data.get('log_path'))
    xml_path = data.get('collision_path')
    xml = [event(r.get('time'), [r.get('collider'), r.get('victim')], 'collision_output')
           for r in ET.parse(xml_path).getroot().findall('collision')] if xml_path else []
    collisions = combine_xml_log(xml, logged['collision'])
    participant_samples = [event(t, [ident], 'traci_participant') for t, ident in checks.get('collision_events', [])]
    unresolved = [r for r in participant_samples if not any(
        x['time_s'] is not None and abs(r['time_s']-x['time_s']) < 1e-6 and
        r['vehicle_ids'][0] in x['vehicle_ids'] for x in collisions)]
    by_tick = defaultdict(set)
    for row in unresolved:
        by_tick[row['time_s']].update(row['vehicle_ids'])
    collisions += [event(t, ids, 'traci_collision_tick_lower_bound') for t, ids in sorted(by_tick.items())]
    teleports = combine_xml_log([event(t,[i],'traci_teleport_start') for t,i in checks.get('teleport_events', [])],
                                logged['teleport'])
    command = checks.get('command', [])
    def option(name):
        index = command.index(name) if name in command else len(command)
        return command[index+1] if index+1 < len(command) else None
    collision_effective = bool(xml_path or 'collision_events' in checks and command)
    teleport_effective = bool('teleport_events' in checks and command)
    return dict(collisions=len(collisions) if collisions or collision_effective else None,
                teleports=len(teleports) if teleports or teleport_effective else None,
                collision_events=collisions, teleport_events=teleports,
                collision_participant_samples=participant_samples,
                collision_count_basis='event_count_lower_bound' if by_tick else 'recorded_incidents',
                collision_check_effective=collision_effective,
                teleport_check_effective=teleport_effective,
                junction_collision_check_explicit=option('--collision.check-junctions') in ('true','1'),
                congestion_timeout_teleport_enabled=float(option('--time-to-teleport')) > 0
                if option('--time-to-teleport') is not None else None,
                teleport_identity_complete=all(r['vehicle_ids'] for r in teleports))
