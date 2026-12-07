"""Static and trajectory-based signal checks, separate from the frozen evaluator."""

import argparse
from collections import defaultdict
from hashlib import sha256
import json
import math
from pathlib import Path
from statistics import mean
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[3]
DEFAULT_REFERENCE = ROOT / 'configs/calibration/j2_signal_reference.json'
GREEN = frozenset('Gg')
OPEN = frozenset('GgyY')
ASPECTS = frozenset('rRyYgGsuoO')
SIDES = ('observed', 'simulated')


def reference(config):
    if isinstance(config, dict):
        return config, {'status': 'inline', 'sha256': sha256(json.dumps(config, sort_keys=True).encode()).hexdigest()}
    if config is None or not Path(config).is_file():
        return {}, {'status': 'unverified_missing_reference', 'sha256': None}
    data = Path(config).read_bytes()
    return json.loads(data), {'status': 'loaded', 'sha256': sha256(data).hexdigest()}


def programs(net, tll_path):
    result = defaultdict(dict)
    roots = [net] + ([ET.parse(tll_path).getroot()] if tll_path else [])
    for root in roots:
        for item in ([root] if root.tag == 'tlLogic' else root.findall('tlLogic')):
            result[item.attrib['id']][item.attrib.get('programID', '0')] = item
    return result


def select_program(options, requested):
    if requested is not None:
        return options.get(str(requested))
    return next(iter(options.values())) if len(options) == 1 else None


def intervals(program):
    at = 0.
    rows = []
    if program is not None:
        for phase in program.findall('phase'):
            end = at + float(phase.attrib['duration'])
            if not math.isfinite(end) or end <= at:
                raise ValueError('Signal phase durations must be finite and positive')
            rows.append((at, end, phase.attrib['state']))
            at = end
    return rows


def phase_kind(state):
    if state and set(state) <= set('rR'):
        return 'all_red'
    if any(x in 'yY' for x in state):
        return 'yellow'
    return 'green' if GREEN.intersection(state) else 'other'


def plan_alignment(rows, program, config):
    plan = config.get('plan', {})
    phase_specs = plan.get('phases', [])
    measured = [{'state': state, 'duration_s': round(end-start, 7), 'kind': phase_kind(state)}
                for start, end, state in rows]
    measured_by_kind = {kind: round(sum(p['duration_s'] for p in measured if p['kind'] == kind), 7)
                        for kind in ('green', 'yellow', 'all_red', 'other')}
    expected_by_kind = {kind: round(sum(p.get('duration_s', 0) for p in phase_specs
                                        if phase_kind(p.get('state', '')) == kind), 7)
                        for kind in ('green', 'yellow', 'all_red', 'other')}
    kind_errors = {kind: round(measured_by_kind[kind]-expected_by_kind[kind], 7) for kind in measured_by_kind}
    span = round(rows[-1][1], 7) if rows else None
    expected_span = plan.get('program_period_s')
    mode = plan.get('program_kind', 'repeating_cycle')
    nominal = (plan.get('cycle_s') or
               plan.get('cycle_reference', {}).get('cycle_s') or
               config.get('phase_reference', {}).get('cycle', {}).get('nominal_cycle_s'))
    expected_cycle = nominal if mode == 'repeating_cycle' else None
    cycle = span if mode == 'repeating_cycle' else None
    period_delta = span-expected_span if span is not None and expected_span is not None else None
    cycle_delta = cycle-expected_cycle if cycle is not None and expected_cycle is not None else None
    phase_match = [r['state'] for r in measured] == [r['state'] for r in phase_specs] if phase_specs and rows else None
    phase_count_match = len(measured) == len(phase_specs) if phase_specs and rows else None
    differences = [{'phase': i, 'expected_s': p['duration_s'], 'actual_s': a['duration_s'],
                    'error_s': round(a['duration_s']-p['duration_s'], 7)}
                   for i, (a, p) in enumerate(zip(measured, phase_specs)) if 'duration_s' in p]
    tolerance = plan.get('duration_tolerance_s', 1e-5)
    checks = [abs(v) <= tolerance for v in (period_delta, cycle_delta) if v is not None]
    if phase_match is not None:
        checks.append(phase_match)
        checks.extend(abs(p['error_s']) <= tolerance for p in differences)
        if all('duration_s' in p for p in phase_specs):
            checks.extend(abs(v) <= tolerance for v in kind_errors.values())
    if phase_count_match is not None:
        checks.append(phase_count_match)
    status = 'matched' if checks and all(checks) else 'mismatch' if checks else 'unverified_missing_reference'
    reference = config.get('phase_reference', {})
    return dict(status=status, program_id=program.get('programID') if program is not None else None,
                program_kind=mode, program_period_s=span, expected_program_period_s=expected_span,
                program_period_error_s=period_delta, cycle_s=cycle, expected_cycle_s=expected_cycle,
                nominal_cycle_reference_s=nominal, cycle_error_s=cycle_delta,
                phase_order_matched=phase_match, phase_count_matched=phase_count_match,
                measured_phase_count=len(measured), expected_phase_count=len(phase_specs),
                phases=measured, phase_duration_errors=differences,
                duration_by_kind_s=measured_by_kind if measured else None,
                expected_duration_by_kind_s=expected_by_kind if phase_specs and rows else None,
                duration_by_kind_error_s=kind_errors if measured and phase_specs else None,
                evidence_source=plan.get('evidence_source', 'unverified_missing_reference'),
                uncertainty=plan.get('uncertainty'), cycle_reference=plan.get('cycle_reference'),
                clearance_reference=plan.get('clearance_reference'),
                phase_reference=reference or {
                    'program_phases': {'evidence_source': plan.get('evidence_source', 'unverified_missing_reference'),
                                       'uncertainty': plan.get('uncertainty')}})


def link_key(link):
    return tuple(link.get(name) for name in ('from', 'to', 'fromLane', 'toLane'))


def static_checks(net, tls, links, rows, config):
    external = {link_key(x): x for x in config.get('expected_links', [])}
    junctions = {j.get('id'): j for j in net.findall('junction')}
    nodes = {e.get('id'): e.get('to') for e in net.findall('edge')}
    by_node = defaultdict(dict)
    used = set()
    errors = []
    rtor = config.get('rtor_rules', [])
    valid = 0
    for link in links:
        key = link_key(link)
        index = int(link.get('linkIndex')) if (link.get('linkIndex') or '').isdigit() else -1
        lamps = {state[index] for _, _, state in rows if 0 <= index < len(state)}
        expected = external.get(key)
        enabled_rtor = any(rule_matches(rule, link) for rule in rtor)
        reasons = []
        if not rows or index < 0 or any(index >= len(s) for _, _, s in rows):
            reasons.append('missing_signal_slot')
        if lamps - ASPECTS:
            reasons.append('invalid_signal_aspect')
        if 's' in lamps and (link.get('dir') != 'r' or config.get('rtor_rules') is not None and not enabled_rtor):
            reasons.append('stop_and_proceed_state_without_rtor_permission')
        if enabled_rtor and (link.get('dir') != 'r' or not lamps.intersection('srR')):
            reasons.append('rtor_rule_incompatible_with_connection')
        if external and (expected is None or index != int(expected['linkIndex'])):
            reasons.append('reference_link_index_mismatch')
        if reasons:
            errors.append(dict(connection=key, link_index=index, via_id=link.get('via'), reasons=reasons))
        else:
            valid += 1
        used.add(key)
        if link.get('via') and index >= 0:
            by_node[nodes.get(link['from']) or tls][link['via']] = index
    for key in external.keys() - used:
        errors.append(dict(connection=key, link_index=external[key]['linkIndex'], reasons=['missing_connection']))
    for rule in rtor:
        if not any(rule_matches(rule, link) for link in links):
            errors.append(dict(rule=rule, reasons=['unmatched_rtor_rule']))
    pairs = set()
    matrix_rows = 0
    missing_matrices = []
    for node, via in by_node.items():
        junction = junctions.get(node)
        internal = junction.get('intLanes', '').split() if junction is not None else []
        requests = junction.findall('request') if junction is not None else []
        if not requests:
            missing_matrices.append(node)
        for request in requests:
            k = int(request.attrib['index'])
            if k >= len(internal) or internal[k] not in via:
                continue
            matrix_rows += 1
            for other, bit in zip(internal, reversed(request.get('foes', ''))):
                if bit == '1' and other in via:
                    pairs.add(tuple(sorted((via[internal[k]], via[other]))))
    conflicts = []
    for i, (start, end, state) in enumerate(rows):
        simultaneous = [(a, b) for a, b in sorted(pairs) if max(a, b) < len(state) and state[a] == state[b] == 'G']
        if simultaneous:
            # Integer seconds whose interval intersects the phase; this is the
            # literal per-second scan requested by the protocol, not a duration
            # rounded to a whole number of phases.
            seconds = list(range(math.ceil(start-1e-8), math.ceil(end-1e-8)))
            conflicts.append(dict(phase=i, start_s=start, end_s=end, conflicting_link_indexes=simultaneous,
                                  conflict_seconds=seconds, steps=len(seconds)))
    denominator = len(links) + len(external.keys() - used) + sum('rule' in r for r in errors)
    verified = bool(rows and matrix_rows and not missing_matrices)
    return (
        dict(status='measured' if verified else 'unverified_missing_conflict_matrix',
             conflict_steps=sum(r['steps'] for r in conflicts) if verified else None,
             conflicting_phase_count=len(conflicts), details=conflicts, matrix_rows=matrix_rows,
             missing_junction_matrices=missing_matrices, step_s=1.0,
             evidence_source='net_xml_request_foes_and_tlLogic_phases',
             uncertainty=dict(note='Conflict is checked only between links represented by the '
                                   'junction request/foes matrix; missing matrices remain unverified.')),
        dict(match_rate=valid/denominator if denominator else None, matched=valid,
             total=denominator, mismatch_count=len(errors), mismatches=errors,
             evidence_source='configured_link_mapping' if external else 'network_and_program_consistency',
             uncertainty=dict(note='Only turned-permission letters and configured reference links '
                                   'are compared; undocumented right-on-red rules stay unverified.')),
    )


def rule_matches(rule, link):
    selectors = ('from', 'to', 'fromLane', 'toLane', 'linkIndex')
    return any(k in rule for k in selectors) and all(
        str(rule[k]) == link.get(k) for k in selectors if k in rule)


def stats(values):
    return dict(bias_s=mean(values) if values else None,
                mae_s=mean(map(abs, values)) if values else None)


def gate_cycle(row, sides):
    """Null offsets retain the reason and do not contribute to any mean."""
    row.update(sides)
    for event, field, missing in (('onset', 'first_cross_s', 'no_initial_queue'),
                                  ('end', 'last_cross_s', 'undersaturated_early_clear')):
        eligible = [bool(sides[s][event+'_eligible']) for s in SIDES]
        row[event+'_eligible'] = all(eligible)
        row[event+'_offset_s'] = sides['simulated'][field]-sides['observed'][field] if all(eligible) else None
        if all(eligible):
            reason = None
        elif any(eligible):
            reason = 'unmatched_cycle'
        elif not any(sides[s]['crossing_count'] for s in SIDES):
            reason = 'empty_cycle'
        else:
            reason = 'window_censored' if any(sides[s].get(event+'_censored') for s in SIDES) else missing
        row[event+'_reason'] = reason
    a, b = (sides[s]['first_start_s'] for s in SIDES)
    row['startup_offset_s'] = b-a if row['onset_eligible'] and a is not None and b is not None else None
    return row


def aggregate_cycles(rows):
    def summary(group, event, offset):
        values = [r[offset] for r in group if r[offset] is not None]
        return dict(**stats(values), eligible_cycles=len(values), total_cycles=len(group),
                    unmatched_cycle_count=sum(r[event+'_reason'] == 'unmatched_cycle' for r in group),
                    status='measured' if values else 'unverified_undersaturated')
    def results(group):
        return dict(onset=summary(group, 'onset', 'onset_offset_s'),
                    end=summary(group, 'end', 'end_offset_s'),
                    startup=summary(group, 'onset', 'startup_offset_s'))
    grouped = defaultdict(list)
    for row in rows:
        grouped[row['movement']].append(row)
    whole = results(rows)
    return dict(**whole['onset'], **whole, cycles=rows,
                cycle_unit='movement_cycle_window',
                unmatched_cycle_count_onset=whole['onset']['unmatched_cycle_count'],
                unmatched_cycle_count_end=whole['end']['unmatched_cycle_count'],
                unmatched_cycle_count_any=sum('unmatched_cycle' in (r['onset_reason'], r['end_reason']) for r in rows),
                by_movement={key: results(group) for key, group in grouped.items()})


def evaluate_signal_timing(net_path, tll_path=None, obs_data=None, sim_outputs=None, reference_config=None):
    net = ET.parse(net_path).getroot()
    config, meta = reference(reference_config)
    catalog = programs(net, tll_path)
    ids = sorted(catalog.keys() | {c.attrib['tl'] for c in net.findall('connection') if c.get('tl')})
    if config.get('tl_id') is not None:
        ids = [config['tl_id']]
    report = dict(reference=meta, controller_ids=ids, controllers={},
                  static_only=obs_data is None or sim_outputs is None,
                  thresholds={key: config.get(key, default) for key, default in (
                      ('onset_sync_bias_threshold_s', 1.), ('discharge_window_coverage_threshold', .95),
                      ('allow_non_right_rlr_sim', 0))})
    comparisons = []
    for tls in ids:
        local = {**config, **config.get('controllers', {}).get(tls, {})}
        available = catalog.get(tls, {})
        program = select_program(available, local.get('program_id'))
        phase_rows = intervals(program)
        links = [c.attrib for c in net.findall('connection') if c.get('tl') == tls]
        conflict, mapping = static_checks(net, tls, links, phase_rows, local)
        controller = dict(protected_phase_conflict_steps=conflict, lane_to_signal_group_mapping=mapping,
                          signal_plan_structure_alignment=plan_alignment(phase_rows, program, local))
        if program is not None and phase_rows and obs_data is not None and sim_outputs is not None:
            from src.calibration.evaluation.signal_trajectories import dynamic_checks
            controller.update(dynamic_checks(net, tls, links, phase_rows, program, local, obs_data, sim_outputs))
        else:
            controller.update({name: {'status': 'not_evaluated_missing_dynamic_inputs' if
                                      obs_data is None or sim_outputs is None else 'unverified_missing_active_program'}
                               for name in ('phase_onset_sync_offset', 'red_light_entry_audit',
                                            'yellow_and_all_red_clearance_alignment', 'cycle_green_discharge_window_match')})
        comparisons.append((tls, phase_rows, program))
        report['controllers'][tls] = controller
    if len(ids) == 1:
        report.update(report['controllers'][ids[0]])
    report['corridor_offset_alignment_error'] = corridor_offsets(catalog, config, comparisons)
    return report


def corridor_offsets(catalog, config, comparisons):
    specs = config.get('corridor_pairs', [])
    applicable = len(catalog) > 1
    if not applicable:
        return {'applicable': False}
    active = {tls: (rows, program) for tls, rows, program in comparisons}
    output = []
    for spec in specs:
        starts = []
        for side in ('upstream', 'downstream'):
            info = spec[side]
            rows, program = active.get(info['tl_id'], ([], None))
            index = info['link_index']
            start = next((a for i, (a, _, state) in enumerate(rows)
                          if 0 <= index < len(state) and state[index] in GREEN and
                          index < len(rows[i-1][2]) and rows[i-1][2][index] not in GREEN), None)
            starts.append(start-float(program.get('offset', 0)) if start is not None else None)
        period, expected = spec.get('cycle_s'), spec.get('reference_offset_s')
        offset = starts[1]-starts[0] if None not in starts else None
        if offset is not None and period:
            offset %= period
        error = abs(offset-expected) if offset is not None and expected is not None else None
        if error is not None and period:
            error = min(error % period, -error % period)
        output.append(dict(pair=spec, offset_s=offset, absolute_error_s=error,
                           status='measured' if error is not None else 'unverified_missing_reference'))
    return dict(applicable=True, pairs=output, status='measured' if output and all(
        r['absolute_error_s'] is not None for r in output) else 'unverified_missing_reference')


def strict_failures(report):
    failures = []
    if not report['controllers']:
        return ['No signal controllers were available for extended validation']
    for tls, metrics in report['controllers'].items():
        conflict = metrics['protected_phase_conflict_steps']
        if conflict['conflict_steps'] != 0 or conflict['conflicting_phase_count']:
            failures.append(f'{tls}: protected conflict or missing conflict evidence')
        if metrics['lane_to_signal_group_mapping']['match_rate'] != 1.:
            failures.append(f'{tls}: incomplete lane-to-signal mapping')
        n = metrics['red_light_entry_audit'].get('simulated', {}).get('non_right_red_entries')
        if n is None or n > report['thresholds']['allow_non_right_rlr_sim']:
            failures.append(f'{tls}: simulated non-right red entries or missing audit')
        sync = metrics['phase_onset_sync_offset']
        threshold = report['thresholds']['onset_sync_bias_threshold_s']
        if sync.get('status') != 'measured' or not sync.get('eligible_cycles'):
            failures.append(f'{tls}: onset synchronization has no paired valid cycles')
        for label, group in [('overall', sync), *sync.get('by_movement', {}).items()]:
            for event in ('onset', 'end'):
                bias = group.get(event, {}).get('bias_s')
                if bias is not None and abs(bias) > threshold:
                    failures.append(f'{tls}: {label} {event} synchronization bias exceeds {threshold:g} s')
    return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--net', required=True, type=Path)
    parser.add_argument('--tll', type=Path)
    parser.add_argument('--ref', type=Path)
    parser.add_argument('--output', type=Path, help='Optional path for the static-only JSON report')
    args = parser.parse_args()
    report = evaluate_signal_timing(args.net, args.tll, reference_config=args.ref)
    text = json.dumps(report, ensure_ascii=False, indent=2)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text+'\n', encoding='utf-8')
    print(text)


if __name__ == '__main__':
    main()
