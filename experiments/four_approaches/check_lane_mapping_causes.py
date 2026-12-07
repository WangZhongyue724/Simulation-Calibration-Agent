"""Isolate initial lane placement and audit north-left queue order."""
import argparse
from itertools import combinations
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from compare_four_approaches import OUTPUT, ROOT, RUN, gate

_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration/evaluation'))

from evaluate import crossing
from trace_four_approach_errors import T0, read_lane_samples

sys.path.insert(0, str(ROOT / 'src/reconstruction/demand'))
from initialize_observed import distance, simulate_aligned

TRIAL = ROOT / 'outputs/archive/four_approaches_initial_lane_anchor_trial/sim'
ANCHORS = {'S1-174': 'S_in_4', 'S1-172': 'E_in_2'}
TIGHT_QUEUE_FOLLOWERS = {'S1-160', 'S1-180', 'S1-193'}
NORTH_SECTIONS = {'garage_225': 225., 'left_pocket_174': 174., 'mouth_147p4': 147.4}


def anchored_run(directory, initial_queue_min_gap=None):
    directory.mkdir(parents=True, exist_ok=True)
    for name in ('complete_cohort.csv', 'complete_cohort.rou.xml', 'observed_trajectories.csv',
                 'comparison.sumocfg', 'diagnostic.net.xml', 'candidate_tls_timeline.csv'):
        shutil.copyfile(RUN / name, directory / name)
    meta = json.loads((RUN / 'manifest.json').read_text('utf-8'))
    for key in ('video', 'simulation_checks', 'artifacts_sha256'):
        meta.pop(key, None)
    if initial_queue_min_gap is not None:
        if not np.isfinite(initial_queue_min_gap) or initial_queue_min_gap <= 0:
            raise ValueError('Initial queue minimum gap must be finite and positive')
        overrides = {ident: initial_queue_min_gap for ident in sorted(TIGHT_QUEUE_FOLLOWERS)}
        route_file = directory / 'complete_cohort.rou.xml'
        tree = ET.parse(route_file)
        types = {element.get('id'): element for element in tree.getroot().findall('vType')}
        for ident, gap in overrides.items():
            types[f'type_{ident}'].set('minGap', str(gap))
        tree.write(route_file, encoding='utf-8', xml_declaration=True)
        meta['initial_queue_min_gap_overrides_m'] = overrides
    (directory / 'manifest.json').write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding='utf-8')
    simulate_aligned(signal_mode='absolute_timeline', directory=directory, require_complete=False,
                     initial_lane_anchors=ANCHORS)
    return meta


def first_motion(samples):
    # First of ten consecutive samples with speed at least 0.5 m/s.
    moving = samples.speed.ge(.5)
    sustained = moving.rolling(10).sum().eq(10)
    pos = np.flatnonzero(sustained)
    if len(pos):
        return samples.t.iloc[pos[0]-9]
    return np.nan


def initial_comparison(meta, observations, measurements, directory):
    cohort = pd.read_csv(RUN / 'complete_cohort.csv').set_index('trajectory')
    metrics = pd.read_csv(OUTPUT / 'per_vehicle.csv').set_index('trajectory')
    old = measurements
    revised = read_lane_samples(ANCHORS, directory=directory).groupby('trajectory')
    audits = [pd.read_csv(folder / 'input_state_audit.csv').set_index('trajectory') for folder in (RUN,directory)]
    shapes = {lane.attrib['id']: [tuple(map(float, point.split(','))) for point in lane.attrib['shape'].split()]
              for lane in ET.parse(RUN / 'diagnostic.net.xml').getroot().iter('lane')}
    rows = []
    for ident in ANCHORS:
        side = cohort.at[ident,'exit_side']
        south = {key: gate(values) for key, *values in meta['legacy_south_exit_gates']}
        spec = south[side] if cohort.at[ident,'approach']=='S' else gate(meta['gates'][side]['exit'])
        old_state = audits[0].loc[ident]
        point = (old_state.x, old_state.y)
        rows.append({
            'trajectory': ident, 'baseline_lane': audits[0].at[ident,'actual_lane'],
            'distance_to_approach_lane_m': distance(point,shapes[ANCHORS[ident]]),
            'distance_to_internal_lane_m': distance(point,shapes[old_state.actual_lane]),
            'trial_lane': audits[1].at[ident,'actual_lane'],
            'trial_position_shift_m': audits[1].at[ident,'position_error_m'],
            'observed_motion_s': first_motion(observations.get_group(ident)),
            'baseline_motion_s': first_motion(old.get_group(ident)),
            'trial_motion_s': first_motion(revised.get_group(ident)),
            'observed_exit_s': metrics.at[ident,'observed_exit_s'],
            'baseline_exit_s': metrics.at[ident,'simulated_exit_s'],
            'trial_exit_s': crossing(revised.get_group(ident),spec),
        })
    return pd.DataFrame(rows)


def queue_audit(north, observations, simulated):
    rows = []
    for record in north.itertuples():
        obs, sim = (groups.get_group(record.trajectory) for groups in (observations, simulated))
        row = {
            'trajectory': record.trajectory, 'exit_error_s': record.simulated_exit_s-record.observed_exit_s,
            'initial_at_083000': record.input_source == 'initial_snapshot',
        }
        for name, y in NORTH_SECTIONS.items():
            spec = dict(axis='y', value=y, sign=-1, lateral_min=-30, lateral_max=2)
            row[f'observed_{name}_s'] = crossing(obs,spec)
            row[f'simulated_{name}_s'] = crossing(sim,spec)
        rows.append(row)
    frame = pd.DataFrame(rows)
    # Use one fixed set for order comparisons at all sections.
    complete = frame.dropna()
    order = []
    columns = [f'{source}_{name}_s' for name in NORTH_SECTIONS for source in ('observed','simulated')]
    positions = complete[columns].to_numpy()
    differences = [positions[j]-positions[i] for i,j in combinations(range(len(complete)),2)]
    usable = np.array([delta for delta in differences if np.all(np.abs(delta)>=.2)])
    for idx, name in enumerate(NORTH_SECTIONS):
        errors = (frame[f'simulated_{name}_s']-frame[f'observed_{name}_s']).abs()
        large_exit_errors = frame.exit_error_s.abs()>=70
        order.append(dict(section=name, vehicles=len(complete), usable_vehicle_pairs=len(usable),
                          reversed_pair_order=int((usable[:,2*idx]*usable[:,2*idx+1]<0).sum()),
                          large_exit_errors_with_section_crossing=int((large_exit_errors & errors.notna()).sum()),
                          large_exit_errors_already_at_70s=int((large_exit_errors & errors.ge(70)).sum())))
    return frame, pd.DataFrame(order)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-output', type=Path, default=TRIAL)
    parser.add_argument('--diagnostic-output', type=Path, default=OUTPUT)
    parser.add_argument('--initial-queue-min-gap', type=float, help='Set minGap for the three tight north queue followers')
    args = parser.parse_args()
    directory = args.run_output.resolve()
    output = args.diagnostic_output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    metrics = pd.read_csv(OUTPUT / 'per_vehicle.csv')
    north = metrics[(metrics.approach=='N') & (metrics.exit_side=='E') & metrics.valid_time_pair]
    ids = set(north.trajectory) | ANCHORS.keys()
    raw = pd.read_csv(RUN / 'post_entry_observed_trajectories.csv')
    raw = raw[raw.trajectory.isin(ids)].copy()
    raw['t'] = (raw.global_time-T0)/1000
    raw['speed'] = raw.v_vel*.3048
    observations = raw.sort_values('t').groupby('trajectory')
    simulated = read_lane_samples(ids).groupby('trajectory')
    frame, order = queue_audit(north, observations, simulated)
    frame.to_csv(output / 'north_left_queue_sections.csv', index=False, float_format='%.4f')
    order.to_csv(output / 'north_left_queue_order.csv', index=False)
    initial_comparison(anchored_run(directory, args.initial_queue_min_gap), observations, simulated, directory).to_csv(
        output / 'initial_lane_anchor_comparison.csv', index=False, float_format='%.4f')
