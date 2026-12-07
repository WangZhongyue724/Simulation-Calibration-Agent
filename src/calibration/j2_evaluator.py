"""Run and score the fixed four-approach J2 calibration scenario."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
from uuid import uuid4
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / 'evaluation'))
from evaluate import CONFIG, ROOT, crossing, dump, error_stats, sha

PROTOCOL = CONFIG / 'j2_calibration_protocol.json'
ORIGINAL_PROTOCOL = CONFIG / 'j2_calibration_protocol_v1.json'
DEFAULT_RUNS = ROOT / 'outputs/experiments/j2_calibration_v2/eval/runs'
SCENE_FILES = ('complete_cohort.csv', 'observed_trajectories.csv', 'diagnostic.net.xml',
               'candidate_tls_timeline.csv', 'comparison.sumocfg')


def protocol(path=PROTOCOL):
    rules = json.loads(path.read_text('utf-8'))
    reference = ROOT / rules['reference']
    for name, digest in rules['reference_sha256'].items():
        if sha(reference / name) != digest:
            raise ValueError(f'Fixed reference changed: {name}')
    return rules, reference


def parameter_values(parameters, rules):
    specs = rules['parameters']
    unknown = set(parameters) - specs.keys()
    if unknown:
        raise ValueError(f'Parameters are closed or unknown: {sorted(unknown)}')
    values = {}
    for name, spec in specs.items():
        value = parameters.get(name, spec['default'])
        if (isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
                or not spec['bounds'][0] <= value <= spec['bounds'][1]):
            raise ValueError(f'{name} must be numeric and within {spec["bounds"]}')
        values[name] = float(value)
    return values


def write_routes(reference, destination, cohort, rules, values):
    types = cohort.set_index('trajectory')[['sumo_vclass', 'approach']]
    tree = ET.parse(reference / 'complete_cohort.rou.xml')
    for node in tree.getroot().findall('vType'):
        ident = node.get('id').removeprefix('type_')
        vehicle = types.loc[ident]
        if vehicle.sumo_vclass != 'passenger':
            continue
        for name, spec in rules['parameters'].items():
            if ident in spec.get('fixed_ids', ()) or (spec['scope'] == 'north_passenger' and vehicle.approach != 'N'):
                continue
            # Leave the baseline XML representation intact for unchanged values.
            if values[name] != spec['default']:
                node.set(name, str(values[name]))
    tree.write(destination / 'complete_cohort.rou.xml', encoding='utf-8', xml_declaration=True)


def gate(spec):
    return dict(zip(('axis', 'value', 'sign', 'lateral_min', 'lateral_max'), spec))


def trajectory_groups(frame):
    return {ident: rows.reset_index(drop=True)
            for ident, rows in frame.sort_values('t').groupby('trajectory', sort=False)}


def read_simulation(path, step, initial_ids, *, include_heading=False):
    rows = []
    frame_number = 0
    for _, frame in ET.iterparse(path, events=('end',)):
        if frame.tag != 'timestep':
            continue
        t = float(frame.get('time'))
        if not math.isclose(t, frame_number * step, abs_tol=1e-7):
            raise ValueError(f'Missing or misaligned FCD frame at {t}')
        frame_number += 1
        ids = set()
        for vehicle in frame.findall('vehicle'):
            ident = vehicle.get('id')
            values = tuple(float(vehicle.get(key)) for key in ('x', 'y', 'speed'))
            if ident in ids or not all(map(math.isfinite, values)):
                raise ValueError(f'Invalid FCD sample {ident} at {t}')
            ids.add(ident)
            row = (ident, t, *values, vehicle.get('lane'))
            if include_heading:
                row += (math.radians(90-float(vehicle.get('angle','nan'))),)
            rows.append(row)
        if frame_number == 1 and initial_ids is not None and ids != initial_ids:
            raise ValueError('Initial FCD vehicle IDs changed')
        frame.clear()
    columns = ['trajectory', 't', 'x', 'y', 'speed', 'lane']
    return pd.DataFrame(rows, columns=columns+(['heading'] if include_heading else []))


def sample_crossing(track, section):
    t = crossing(track, section)
    if t is None:
        return None
    index = max(0, track.t.searchsorted(t + 1e-9, side='right') - 1)
    return t, float(np.interp(t, track.t, track.speed)), track.lane.iloc[index]


def region_queue(samples, cohort, queue, times, step):
    ymin, ymax = queue['north_range_y_m']
    lanes = sorted(set(queue['simulated_lane_codes'].values()))
    data = samples.loc[samples.y.between(ymin, ymax) & samples.lane.isin(lanes)
                       & samples.speed.lt(queue['stopped_speed_m_s'])].copy()
    data['tick'] = np.rint(data.t / step).astype(int)
    data = data.sort_values(['trajectory', 'lane', 'tick'])
    changed = data.trajectory.ne(data.trajectory.shift()) | data.lane.ne(data.lane.shift())
    start = changed | data.tick.diff().ne(1)
    elapsed = (data.tick - data.groupby(start.cumsum()).tick.transform('first')) * step
    data = data[elapsed >= queue['stopped_min_s'] - 1e-8]
    data = data.assign(length_m=data.trajectory.map(cohort.set_index('trajectory').length_m))
    counts = {}
    for (tick, lane), group in data.groupby(['tick', 'lane']):
        front = ymin
        count = 0
        for car in group.sort_values('y').itertuples():
            gap_limit = queue['max_net_gap_m'] if count else queue['max_head_distance_m']
            if car.y - front > gap_limit:
                break
            front = car.y + car.length_m
            count += 1
        counts[(tick, lane)] = count
    return np.array([[counts.get((round(t / step), lane), 0) for lane in lanes] for t in times])


def extract_exits(groups, cohort, meta, horizon):
    south = {side: gate(spec) for side, *spec in meta['legacy_south_exit_gates']}
    general = {side: gate(spec['exit']) for side, spec in meta['gates'].items()}
    exits = {}
    for car in cohort.itertuples():
        spec = (south if car.approach == 'S' else general)[car.exit_side]
        event = crossing(groups[car.trajectory], spec)
        if event is None or event > horizon:
            raise ValueError(f'{car.trajectory} missing expected exit within {horizon}s')
        exits[car.trajectory] = event
    return exits


def evaluate_samples(observed, simulated, cohort, meta, rules, output):
    if set(observed.trajectory) != set(cohort.trajectory) or set(simulated.trajectory) != set(cohort.trajectory):
        raise ValueError('Trajectory IDs differ from the fixed cohort')
    lanes = sorted(set(rules['queue']['simulated_lane_codes'].values()))
    lane_map = {**rules['queue']['simulated_lane_codes'], **rules['discharge_internal_lanes']}
    simulated = simulated.assign(lane=simulated.lane.map(lane_map))
    obs = trajectory_groups(observed)
    sim = trajectory_groups(simulated)
    obs_exit = extract_exits(obs, cohort, meta, rules['exit_horizon_s'])
    sim_exit = extract_exits(sim, cohort, meta, rules['exit_horizon_s'])
    pairs = []
    for name, (approach, destination) in rules['travel_groups'].items():
        selected = cohort[(cohort.approach == approach) & (cohort.exit_side == destination)
                          & (cohort.input_source != 'initial_snapshot')]
        section = gate(rules['entry_sections'][approach])
        for ident in selected.trajectory:
            a = sample_crossing(obs[ident], section)
            if a is None:
                continue  # Eligibility uses the fixed observed reference only.
            b = sample_crossing(sim[ident], section)
            if b is None or b[0] >= sim_exit[ident] or a[0] >= obs_exit[ident]:
                raise ValueError(f'Invalid required entry-to-exit pair: {ident}')
            pairs.append(dict(trajectory=ident, group=name, observed_time_s=obs_exit[ident]-a[0],
                              simulated_time_s=sim_exit[ident]-b[0], observed_entry_speed_m_s=a[1],
                              simulated_entry_speed_m_s=b[1]))
    pairs = pd.DataFrame(pairs)
    travel = {}
    speeds = {}
    for name in rules['travel_groups']:
        pair = pairs[pairs.group == name]
        if pair.empty:
            raise ValueError(f'Empty fixed travel group {name}')
        travel[name] = error_stats(pair.observed_time_s, pair.simulated_time_s)
        speeds[name] = error_stats(pair.observed_entry_speed_m_s, pair.simulated_entry_speed_m_s)

    times = np.arange(*rules['dynamic_window_s'], rules['dynamic_sample_s'])
    time_data = {'time_s': times}
    prefix = ('observed', 'simulated')
    queue = [region_queue(s, cohort, rules['queue'], times, rules['step_s']) for s in (observed, simulated)]
    left = cohort.loc[(cohort.approach == 'N') & (cohort.exit_side == 'E'), 'trajectory']
    discharge = []
    unmapped = {}
    for label, groups in zip(prefix, (obs, sim)):
        passed = {lane: [] for lane in lanes}
        unmapped[label] = []
        events = []
        for ident in left:
            event = sample_crossing(groups[ident], gate(rules['north_discharge_section']))
            if event is None:
                raise ValueError(f'Missing north left discharge crossing: {label} {ident}')
            t, speed, lane = event
            events.append(dict(trajectory=ident, time_s=t, speed_m_s=speed, lane=lane))
            if lane in passed:
                passed[lane].append(t)
            else:
                unmapped[label].append(ident)
        pd.DataFrame(events).to_csv(output / f'north_left_passages_{label}.csv', index=False)
        if unmapped[label]:
            raise ValueError(f'Unknown lane at north left discharge: {label} {unmapped[label]}')
        discharge.append(np.column_stack([np.searchsorted(sorted(passed[lane]), times, side='right')
                                          for lane in lanes]))
    for label, q, d in zip(prefix, queue, discharge):
        for index, lane in enumerate(lanes):
            time_data[f'{label}_queue_lane{lane}'] = q[:, index]
            time_data[f'{label}_discharge_lane{lane}'] = d[:, index]
    pd.DataFrame(time_data).to_csv(output / 'queue_discharge.csv', index=False)
    pairs.to_csv(output / 'travel_pairs.csv', index=False)
    exit_errors = pd.Series(sim_exit) - pd.Series(obs_exit)
    left_errors = exit_errors.loc[left]
    metrics = dict(travel_time_mae_s=float(np.mean([s['mae'] for s in travel.values()])),
                   queue_length_mae_veh=float(np.abs(queue[1]-queue[0]).mean()),
                   cumulative_discharge_mae_veh=float(np.abs(discharge[1]-discharge[0]).mean()))
    diagnostics = dict(travel_by_group=travel, section_speed_by_group=speeds, exit_pairs=len(exit_errors),
                       all_exit_mae_s=float(exit_errors.abs().mean()), left_exit_mae_s=float(left_errors.abs().mean()),
                       left_early_70=int(left_errors.le(-70).sum()), left_late_70=int(left_errors.ge(70).sum()),
                       queue_mae_by_lane=dict(zip(map(str, lanes), np.abs(queue[1]-queue[0]).mean(axis=0).tolist())),
                       unmapped_north_left_discharge=unmapped)
    return metrics, diagnostics


def validate_run(run, reference, meta, cohort):
    checks = meta.get('simulation_checks', {})
    for name in ('collision_events', 'teleport_events', 'unfinished_route_ids'):
        if name not in checks or checks[name]:
            raise ValueError(f'Missing audit or nonempty {name}: {checks.get(name)}')
    if checks.get('completed') != len(cohort) or checks.get('input_vehicles') != len(cohort):
        raise ValueError('Incomplete simulation cohort')
    signals = pd.read_csv(run / 'actual_signal_states.csv').set_index('time_s').state
    expected = pd.read_csv(reference / 'actual_signal_states.csv').set_index('time_s').state
    common = expected.index.intersection(signals.index)
    if not len(common) or not signals.loc[common].equals(expected.loc[common]):
        raise ValueError('Applied signal states differ on the common clock')
    fixed = pd.read_csv(reference / 'input_states.csv').set_index('trajectory').sort_index()
    plan = pd.read_csv(run / 'input_states.csv').set_index('trajectory').sort_index()
    fields = ['tick', 'x', 'y', 'speed_m_s', 'angle_deg', 'vehicle_class', 'edge_hint', 'lane_hint_id']
    if not plan[fields].equals(fixed[fields]):
        raise ValueError('Observed input requests or lane mapping changed')
    audit = pd.read_csv(run / 'input_state_audit.csv')
    if audit.trajectory.duplicated().any() or set(audit.trajectory) != set(cohort.trajectory):
        raise ValueError('Incomplete or duplicate input audit')
    north = audit[(audit.approach == 'N') & (audit.kind != 'initial')]
    return dict(north_insertions_delayed=int(north.insertion_delay_s.gt(0).sum()),
                north_max_insert_delay_s=float(north.insertion_delay_s.max()),
                collisions=0, teleports=0)


def evaluate(parameters, seed, *, output_root=DEFAULT_RUNS):
    """Return a JSON-serializable score, diagnostics and paths to the run logs."""
    rules, reference = protocol()
    protocol_hash = sha(PROTOCOL)
    values = parameter_values(parameters, rules)
    if isinstance(seed, bool) or not isinstance(seed, int) or seed not in rules['seeds']:
        raise ValueError(f'Seed must be in the fixed seed list {rules["seeds"]}')
    payload = json.dumps([protocol_hash, values, seed], sort_keys=True).encode()
    stem = hashlib.sha256(payload).hexdigest()[:16] + f'_seed{seed}'
    output_root = Path(output_root).resolve()
    output_root.mkdir(parents=True, exist_ok=True)
    # Keep each execution isolated, including retries or concurrent workers.
    run = output_root / (stem + '_' + uuid4().hex[:12])
    run.mkdir()
    cohort = pd.read_csv(reference / 'complete_cohort.csv')
    logs = {key: str(run / name) for key, name in
            [('sumo', 'run.log'), ('runner', 'runner.log'), ('manifest', 'manifest.json')]}
    result = dict(protocol=rules['id'], protocol_sha256=protocol_hash, parameters=values, seed=seed,
                  output_directory=str(run), logs=logs, valid=False, objective=None, metrics={}, diagnostics={})
    try:
        for filename in SCENE_FILES:
            shutil.copyfile(reference / filename, run / filename)
        write_routes(reference, run, cohort, rules, values)
        meta = json.loads((reference / 'manifest.json').read_text('utf-8'))
        for key in ('simulation_checks', 'video', 'artifacts_sha256'):
            meta.pop(key, None)
        dump(run / 'manifest.json', meta)
        with (run / 'runner.log').open('w', encoding='utf-8') as log:
            subprocess.run([sys.executable, str(Path(__file__).resolve()), '--simulate-only', str(run), '--seed',
                            str(seed)], stdout=log, stderr=subprocess.STDOUT, check=True)
        meta = json.loads((run / 'manifest.json').read_text('utf-8'))
        if meta['simulation_checks']['seed'] != seed:
            raise ValueError('Applied seed differs from requested seed')
        diagnostics = validate_run(run, reference, meta, cohort)
        observed = pd.read_csv(reference / 'post_entry_observed_trajectories.csv').rename(columns={'lane_id': 'lane'})
        observed['t'] = (observed.global_time - meta['simulation_time_origin_unix_ms']) / 1000
        observed['speed'] = observed.v_vel * .3048
        initial_ids = set(cohort.loc[cohort.input_source == 'initial_snapshot', 'trajectory'])
        simulated = read_simulation(run / 'simulation.fcd.xml', rules['step_s'], initial_ids)
        metrics, measurement_diagnostics = evaluate_samples(observed, simulated, cohort, meta, rules, run)
        contributions = {key: dict(**spec, error=metrics[key], contribution=metrics[key]*spec['weight']/spec['scale'])
                         for key, spec in rules['objectives'].items()}
        if sha(PROTOCOL) != protocol_hash:
            raise ValueError('Evaluation protocol changed during the run')
        result.update(valid=True, objective=sum(item['contribution'] for item in contributions.values()),
                      metrics=metrics, contributions=contributions,
                      diagnostics={**diagnostics, **measurement_diagnostics})
    except (OSError, ValueError, KeyError, AssertionError, subprocess.CalledProcessError) as error:
        result['diagnostics']['error'] = str(error)
    dump(run / 'metrics.json', result)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--parameters', default='{}', help='JSON parameter overrides')
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--output-root', type=Path, default=DEFAULT_RUNS)
    parser.add_argument('--simulate-only', type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.simulate_only:
        sys.path.insert(0, str(ROOT / 'src/reconstruction/demand'))
        from initialize_observed import simulate_aligned
        simulate_aligned(signal_mode='absolute_timeline', seed=args.seed, directory=args.simulate_only,
                         require_complete=False, queue_checked_north=True,
                         initial_lane_anchors={'S1-174': 'S_in_4', 'S1-172': 'E_in_2'})
    else:
        result = evaluate(json.loads(args.parameters), args.seed, output_root=args.output_root)
        print(json.dumps(result, indent=2, ensure_ascii=False))
        sys.exit(0 if result['valid'] else 2)
