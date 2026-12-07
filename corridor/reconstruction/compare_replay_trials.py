"""Compare corridor repairs on a fixed set of paired observations."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from corridor.reconstruction.replay_trials import REVIEW


KEYS = ['vehicle_id', 'junction', 'movement']


def signal_counts(path, period, matched):
    program = ET.parse(path / f'period{period}.add.xml').getroot()
    states = {item.get('id'): np.asarray([list(phase.get('state')) for phase in item
                       for _ in range(round(float(phase.get('duration')) * 10))])
              for item in program}
    categories = {}
    for junction, events in matched.groupby('junction'):
        timeline = states[junction]
        step = np.rint(events.observed_s.to_numpy() * 10).astype(int)
        step = step.clip(0, len(timeline) - 1)
        indices = events.link_index.to_numpy(dtype=int)
        lamps = timeline[step, indices]
        near = np.zeros(len(events), dtype=bool)
        for offset in range(-3, 4):
            near |= np.isin(timeline[(step + offset).clip(0, len(timeline) - 1), indices], list('Ggys'))
        labels = np.select([np.isin(lamps, ['G', 'g']), lamps == 'y', lamps == 's', near],
                           ['green', 'yellow', 'stop_yield', 'within_0_3s'], default='red')
        categories.update(zip(events.index, labels))
    return matched.assign(signal_state=pd.Series(categories, dtype=str)).groupby(
        ['junction', 'movement', 'right_turn', 'signal_state']).size()


def compare(root, selected, seeds):
    baseline = root / 'trials/baseline/seed42'
    trial = root / 'trials' / selected
    periods, junctions, movement_rows, queue_rows, discharge_rows, signal_rows = [], [], [], [], [], []
    for seed in seeds:
        for period in (1, 2):
            before = baseline / f'period{period}'
            after = trial / f'seed{seed}/period{period}'
            left = json.loads((before / 'evaluation.json').read_text('utf-8'))
            right = json.loads((after / 'evaluation.json').read_text('utf-8'))
            row = {'period': period, 'seed': seed,
                   **{f'before_{key}': value for key, value in left['safety'].items()},
                   **{f'after_{key}': value for key, value in right['safety'].items()},
                   'j1_depart_delay_p95_before_s': left['j1_ramp_depart_delay_p95_s'],
                   'j1_depart_delay_p95_after_s': right['j1_ramp_depart_delay_p95_s'],
                   'j1_depart_delay_max_after_s': right['j1_ramp_depart_delay_max_s'],
                   **{f'presence_{key}_before': value for key, value in left['presence_mean'].items()},
                   **{f'presence_{key}_after': value for key, value in right['presence_mean'].items()},
                   **{f'presence_mae_{key}_before': value for key, value in left['presence_absolute_error'].items()},
                   **{f'presence_mae_{key}_after': value for key, value in right['presence_absolute_error'].items()}}
            status = right['safety']
            row['safety_passed'] = (status['inserted'] == status['demand'] and
                                    not any(status[key] for key in ('collisions', 'teleports', 'sumo_errors')))
            periods.append(row)
            original = pd.read_csv(before / 'paired_stopline_crossings.csv')
            candidate = pd.read_csv(after / 'paired_stopline_crossings.csv')
            for version, path, events in [('before', before, original), ('after', after, candidate)]:
                counts = signal_counts(path, period, events)
                for (junction, movement, right_turn, state), count in counts.items():
                    signal_rows.append({'period': period, 'seed': seed, 'version': version,
                                        'junction': junction, 'movement': movement, 'right_turn': right_turn,
                                        'model_lamp_at_observed_crossing': state, 'count': int(count)})
            joined = original.merge(candidate[KEYS + ['simulated_s', 'cross_error_s']], on=KEYS,
                                    suffixes=('_before', '_after'), validate='one_to_one')
            common = joined.dropna(subset=['cross_error_s_before', 'cross_error_s_after'])
            for keys, rows, output in [
                (['junction'], joined.groupby(['junction']), junctions),
                (['junction', 'movement'], joined.groupby(['junction', 'movement']), movement_rows),
            ]:
                for indices, group in rows:
                    same = common.loc[group.index.intersection(common.index)]
                    record = dict(zip(keys, indices))
                    record.update(period=period, seed=seed, observed=len(group), fixed_pairs=len(same))
                    for stage in ('before', 'after'):
                        values = same[f'cross_error_s_{stage}']
                        record[f'crossing_coverage_{stage}'] = group[f'cross_error_s_{stage}'].notna().mean()
                        record[f'mae_{stage}_s'] = values.abs().mean()
                        record[f'p95_{stage}_s'] = values.abs().quantile(.95)
                        record[f'early_60_{stage}'] = int(values.le(-60).sum())
                        record[f'late_60_{stage}'] = int(values.ge(60).sum())
                    output.append(record)
            for source, attribute in [(candidate, 'observed_s'), (candidate, 'simulated_s')]:
                observed = attribute == 'observed_s'
                events = source.dropna(subset=[attribute]).copy()
                events['window_start_s'] = (events[attribute] // 100 * 100).astype(int)
                counts = events.groupby(['junction', 'movement', 'window_start_s']).size()
                for (junction, movement, start), count in counts.items():
                    discharge_rows.append({'period': period, 'seed': seed, 'junction': junction,
                                           'movement': movement, 'bin_start_s': start,
                                           'series': 'observed' if observed else 'simulated', 'count': int(count)})
            queue = pd.read_csv(before / 'queues.csv').merge(pd.read_csv(after / 'queues.csv'),
                       on=['junction', 'approach_edge'], validate='one_to_one', suffixes=('_before', '_after'))
            queue_rows.extend(queue.assign(period=period, seed=seed).to_dict(orient='records'))
    for name, rows in [('safety_and_presence', periods), ('junction_comparison', junctions),
                       ('movement_comparison', movement_rows), ('approach_queue_comparison', queue_rows),
                       ('discharge_by_100s_bin', discharge_rows), ('signal_alignment', signal_rows)]:
        pd.DataFrame(rows).to_csv(root / f'{name}.csv', index=False)
    verdict = {'trial': selected, 'historical_baseline_seed': 42, 'candidate_seeds': seeds,
               'safety_passed_all_trials': all(row['safety_passed'] for row in periods),
               'window_validation': 'two inspected development recordings',
               'crossing_comparison': 'fixed same vehicle, junction and movement in each pair'}
    (root / 'selected_trial.json').write_text(json.dumps(verdict, indent=2), encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial')
    parser.add_argument('--root', default=REVIEW, type=Path)
    parser.add_argument('--seeds', default=[42, 43, 44], type=int, nargs='+')
    args = parser.parse_args()
    compare(args.root, args.trial, args.seeds)
