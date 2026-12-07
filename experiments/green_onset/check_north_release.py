"""Test a later green onset and compare discharge times at a shared section."""
import argparse
from bisect import bisect_right
from pathlib import Path
import json
import shutil
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/reconstruction/demand'))
from initialize_observed import simulate_aligned

BASE = ROOT / 'outputs/experiments/four_approaches_rsm_minus30/sim'
TRIAL = ROOT / 'outputs/archive/four_approaches_north_release_trial/sim'
SOUTH_TRIAL = ROOT / 'outputs/archive/four_approaches_north_south_release_trial/sim'
REFINED_TRIAL = ROOT / 'outputs/archive/four_approaches_green_onset_trial/sim'
EAST_WEST_TRIAL = ROOT / 'outputs/archive/four_approaches_09/sim'
TIMING = ROOT / 'outputs/experiments/signal_timing/eval'
PRIOR_INTERVALS = ROOT / 'outputs/archive/south_only/sim/signal_versions/after_signal_change/inferred_phase_intervals.csv'
T0 = 1118935800000
DELAY = 1.5
NORTH_LINKS = {1: (4, 5, 6), 6: (0, 1, 2, 3)}
SOUTH_LINKS = {2: (11, 12, 13)}
EAST_WEST_LINKS = {3: (6, 7, 8, 9, 10), 4: (16, 17, 18, 19)}


def prepare(base, trial, approach, links, windows=None):
    trial.mkdir(parents=True, exist_ok=True)
    for name in ('complete_cohort.csv', 'complete_cohort.rou.xml', 'observed_trajectories.csv', 'comparison.sumocfg'):
        shutil.copyfile(base / name, trial / name)
    if windows is None:
        intervals = pd.read_csv(PRIOR_INTERVALS)
        windows = intervals[intervals.phase.isin(links)].copy()
        for field in ('start', 'green_end', 'yellow_end'):
            windows[field] = (windows[field] - 2).round(7)
        windows['delayed_start'] = (windows.start + DELAY).round(7)
    if (windows.delayed_start >= windows.green_end).any():
        raise ValueError('A delayed phase must retain positive green time')
    sources = pd.read_csv(base / 'candidate_tls_timeline.csv')
    stops = sources.start_s.tolist()
    cuts = sorted(set(stops + sources.end_s.tolist() + [
        t for x in windows.itertuples() for t in (x.start, x.delayed_start) if 0 < t < 900
    ]))
    states = []
    for start, end in zip(cuts, cuts[1:]):
        center = (start + end) / 2
        status = list(sources.state.iloc[bisect_right(stops, center)-1])
        active_delays = windows[(windows.start <= center) & (center < windows.delayed_start)]
        for phase in active_delays.phase:
            for link in links[phase]:
                # The trial preserves the relevant right-turn overlap links.
                status[link] = 'r'
        value = ''.join(status)
        if states and states[-1]['state'] == value:
            states[-1]['end_s'] = end
        else:
            states.append({'start_s': start, 'end_s': end, 'state': value})
    tree = ET.parse(base / 'diagnostic.net.xml')
    program = tree.getroot().find("./tlLogic[@id='J2']")
    program.set('programID', f'RSM_MINUS30_{approach.upper()}_RELEASE_TRIAL')
    for phase in list(program):
        program.remove(phase)
    for row in states:
        ET.SubElement(program, 'phase', duration=f'{row["end_s"]-row["start_s"]:.7f}', state=row['state'])
    ET.indent(tree, space='  ')
    tree.write(trial / 'diagnostic.net.xml', encoding='utf-8', xml_declaration=True)
    pd.DataFrame(states).to_csv(trial / 'candidate_tls_timeline.csv', index=False, float_format='%.7f')
    windows.to_csv(trial / f'{approach}_phase_windows.csv', index=False, float_format='%.3f')
    meta = json.loads((base / 'manifest.json').read_text('utf-8'))
    for key in ('video', 'simulation_checks', 'artifacts_sha256'):
        meta.pop(key, None)
    if approach == 'adaptive':
        meta['per_cycle_green_start_review'] = True
    elif approach == 'east_west':
        meta['east_west_green_start_review'] = True
    else:
        meta[f'{approach}_green_start_delay_s'] = DELAY
    meta['signal'] = 'RSM -30s clock candidate with later green starts for discharge tests'
    (trial / 'manifest.json').write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding='utf-8')


def crossing(previous, current, gate):
    t0, x0, y0 = previous
    t1, x1, y1 = current
    axis, location, direction, low, high = gate
    a0, b0, a1, b1 = (x0, y0, x1, y1) if axis == 'x' else (y0, x0, y1, x1)
    if (0 < t1-t0 <= .101 and direction*(a0-location)<0<=direction*(a1-location)
            and low<=b0<=high and low<=b1<=high):
        return t0 + (t1-t0) * (location-a0) / (a1-a0)
    return None


def simulated_crossings(directory, ids, gate):
    result, previous = {}, {}
    for _, frame in ET.iterparse(directory / 'simulation.fcd.xml', events=('end',)):
        if frame.tag != 'timestep':
            continue
        time = float(frame.get('time'))
        for vehicle in frame:
            ident = vehicle.get('id')
            if ident not in ids or ident in result:
                continue
            xy = (time, float(vehicle.get('x')), float(vehicle.get('y')))
            if ident in previous:
                moment = crossing(previous[ident], xy, gate)
                if moment is not None:
                    result[ident] = moment
            previous[ident] = xy
        frame.clear()
    return result


def analyze(base, trial, approach, entry_side, phases, gate, adjustments=None):
    cohort = pd.read_csv(base / 'complete_cohort.csv')
    cohort = cohort[(cohort.approach == entry_side) & cohort.exit_side.isin(phases)]
    ids = set(cohort.trajectory)
    observed = pd.read_csv(BASE / 'post_entry_observed_trajectories.csv')
    observed = observed[observed.trajectory.isin(ids)].sort_values('global_time')
    actual = {}
    for ident, group in observed.groupby('trajectory'):
        points = zip((group.global_time-T0)/1000, group.x, group.y)
        previous = next(points)
        for current in points:
            moment = crossing(previous, current, gate)
            if moment is not None:
                actual[ident] = moment
                break
            previous = current
    data = cohort[['trajectory', 'exit_side']].copy()
    data['phase'] = data.exit_side.map(phases)
    data['observed_s'] = data.trajectory.map(actual)
    for label, directory in [('baseline', base), ('trial', trial)]:
        data[f'{label}_s'] = data.trajectory.map(simulated_crossings(directory, ids, gate))
        data[f'{label}_minus_observed_s'] = data[f'{label}_s']-data.observed_s
    data.to_csv(trial / f'{approach}_crossing_comparison.csv', index=False, float_format='%.3f')
    windows = pd.read_csv(TIMING / 'candidate_signal_timing_0830_0835.csv')
    rows = []
    for window in windows[windows.phase.isin(set(phases.values())-{0})].itertuples():
        cohort = data[data.phase == window.phase]
        start, later = (window.start, window.start+(DELAY if approach=='north' or window.phase==2 else 0))
        if adjustments is not None:
            start, later = adjustments.loc[(window.phase, window.RSM_TIME), ['start', 'delayed_start']]
        row = {'phase': window.phase, 'baseline_green_start_s': start,
               'trial_green_start_s': later,
               'green_end_s': window.green_end}
        for name in ('observed', 'baseline', 'trial'):
            values = cohort[f'{name}_s']
            row[f'{name}_first_crossing_s'] = values[values.between(window.start-4, window.yellow_end+2)].min()
        rows.append(row)
    pd.DataFrame(rows).to_csv(trial / f'{approach}_first_crossing_by_cycle.csv', index=False, float_format='%.3f')
    paired = data.dropna(subset=['observed_s', 'baseline_s', 'trial_s'])
    print(paired.groupby('phase')[['baseline_minus_observed_s', 'trial_minus_observed_s']].agg(['count', 'median']))


def restart_based_windows(links, already_delayed=()):
    intervals = pd.read_csv(PRIOR_INTERVALS)
    windows = intervals[intervals.phase.isin(links)].copy()
    for field in ('start', 'green_end', 'yellow_end'):
        windows[field] = (windows[field] - 2).round(7)
    windows = windows[(windows.start >= 0) & (windows.start < 300)]
    earliest = pd.read_csv(TIMING / 'earliest_observed_restart_by_phase_cycle.csv')
    windows = windows.merge(earliest[['RSM_TIME', 'phase', 'restart_s', 'trajectory']],
                            on=['RSM_TIME', 'phase'], how='left', validate='one_to_one')
    windows['start'] = (windows.start + windows.phase.isin(already_delayed) * DELAY).round(7)
    # Leave 0.3 s before the observed restart as a minimal test allowance.
    # Bound the extra delay because a queue can start well after green.
    target = (np.floor((windows.restart_s-.3)*10+1e-9)/10).fillna(windows.start)
    extra = (target - windows.start).clip(lower=0, upper=DELAY)
    windows['delayed_start'] = (windows.start + extra.where(extra >= .1, 0)).round(7)
    return windows


def add_logged_green_starts(windows, trial, representative_link):
    states = pd.read_csv(trial / 'actual_signal_states.csv')
    for phase, link in representative_link.items():
        green = states.state.str[link] == 'G'
        starts = states.loc[green & ~green.shift(fill_value=False), 'time_s']
        mask = windows.phase == phase
        windows.loc[mask, 'sumo_green_start_s'] = windows.loc[mask, 'delayed_start'].map(
            lambda expected: min(starts, key=lambda actual: abs(actual-expected)))


def refine():
    links = {**NORTH_LINKS, **SOUTH_LINKS, 5: (14, 15)}
    windows = restart_based_windows(links, already_delayed=(1, 2, 6))
    prepare(SOUTH_TRIAL, REFINED_TRIAL, 'adaptive', links, windows)
    simulate_aligned(signal_mode='absolute_timeline', directory=REFINED_TRIAL, require_complete=False)
    add_logged_green_starts(windows, REFINED_TRIAL, {1: 4, 2: 11, 5: 14, 6: 1})
    windows.to_csv(REFINED_TRIAL / 'adaptive_phase_windows.csv', index=False, float_format='%.3f')
    adjustments = windows.set_index(['phase', 'RSM_TIME'])
    analyze(SOUTH_TRIAL, REFINED_TRIAL, 'north', 'N', {'E': 1, 'S': 6},
            ('y', 147.4, -1, -float('inf'), 1), adjustments)
    analyze(SOUTH_TRIAL, REFINED_TRIAL, 'south', 'S', {'N': 2, 'W': 5, 'E': 0},
            ('y', 107, 1, 0, 20), adjustments)


def refine_east_west():
    windows = restart_based_windows(EAST_WEST_LINKS)
    prepare(REFINED_TRIAL, EAST_WEST_TRIAL, 'east_west', EAST_WEST_LINKS, windows)
    simulate_aligned(signal_mode='absolute_timeline', directory=EAST_WEST_TRIAL, require_complete=False)
    add_logged_green_starts(windows, EAST_WEST_TRIAL, {3: 7, 4: 17})
    windows.to_csv(EAST_WEST_TRIAL / 'east_west_phase_windows.csv', index=False, float_format='%.3f')
    adjustments = windows.set_index(['phase', 'RSM_TIME'])
    analyze(REFINED_TRIAL, EAST_WEST_TRIAL, 'east', 'E', {'W': 3, 'S': 3},
            ('x', 14, -1, 128, 144), adjustments)
    analyze(REFINED_TRIAL, EAST_WEST_TRIAL, 'west', 'W', {'E': 4, 'N': 4},
            ('x', -18, 1, 112, 130), adjustments)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    options = parser.add_mutually_exclusive_group()
    options.add_argument('--south', action='store_true', help='Test south through on top of the north trial')
    options.add_argument('--refine', action='store_true', help='Refine each cycle from observed restart evidence')
    options.add_argument('--east-west', action='store_true', help='Refine the east and west phases')
    args = parser.parse_args()
    if args.east_west:
        refine_east_west()
    elif args.refine:
        refine()
    elif args.south:
        prepare(TRIAL, SOUTH_TRIAL, 'south', SOUTH_LINKS)
        simulate_aligned(signal_mode='absolute_timeline', directory=SOUTH_TRIAL, require_complete=False)
        analyze(TRIAL, SOUTH_TRIAL, 'south', 'S', {'N': 2, 'W': 5, 'E': 0}, ('y', 107, 1, 0, 20))
    else:
        prepare(BASE, TRIAL, 'north', NORTH_LINKS)
        simulate_aligned(signal_mode='absolute_timeline', directory=TRIAL, require_complete=False)
        analyze(BASE, TRIAL, 'north', 'N', {'E': 1, 'S': 6}, ('y', 147.4, -1, -float('inf'), 1))
