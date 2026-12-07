"""Compare native corridor candidates on seed-matched common crossings."""

import argparse
import json
from pathlib import Path

import pandas as pd

from corridor.reconstruction.audit_j2_cycles import BASELINE
from corridor.reconstruction.replay_trials import REVIEW


KEYS = ['vehicle_id', 'junction', 'movement']


def compare(output, names, baseline_name=BASELINE):
    score, checks, key_vehicles, queues = [], [], [], []
    for name in names:
        trial_root = REVIEW / 'trials' / name
        for candidate in sorted(trial_root.glob('seed*/period*')):
            if not (candidate/'evaluation.json').exists():
                continue
            seed, period = int(candidate.parent.name[4:]), int(candidate.name[6:])
            baseline = REVIEW / 'trials' / baseline_name / candidate.parent.name / candidate.name
            identifiers = dict(trial=name, seed=seed, period=period)
            for side, path in [('baseline', baseline), ('candidate', candidate)]:
                evaluation = json.loads((path/'evaluation.json').read_text(encoding='utf-8'))
                checks.append(dict(**identifiers, side=side, **evaluation['safety']))
            queue_before = pd.read_csv(baseline/'queues.csv')
            queue_after = pd.read_csv(candidate/'queues.csv')
            paired_queues = queue_before.merge(queue_after, on=['junction', 'approach_edge', 'observed_stop_p95'],
                                               validate='one_to_one', suffixes=('_before', '_after'))
            queues.extend(paired_queues.assign(**identifiers).to_dict(orient='records'))
            columns = KEYS + ['observed_s', 'simulated_s', 'cross_error_s']
            before, after = (pd.read_csv(path/'paired_stopline_crossings.csv', usecols=columns)
                             for path in (baseline, candidate))
            joined = before.merge(after, on=KEYS + ['observed_s'], suffixes=('_before', '_after'),
                                  validate='one_to_one')
            if len(joined) != len(before) or len(joined) != len(after):
                raise ValueError(f'Observation cohort changed: {candidate}')
            for (junction, movement), rows in joined.groupby(['junction', 'movement']):
                fixed = rows.dropna(subset=['cross_error_s_before', 'cross_error_s_after'])
                result = dict(**identifiers, junction=junction, movement=movement, pairs=len(fixed))
                for side in ('before', 'after'):
                    error = fixed[f'cross_error_s_{side}']
                    result.update({f'paired_{side}': int(rows[f'cross_error_s_{side}'].count()),
                                   f'mae_{side}_s': error.abs().mean(),
                                   f'early_{side}': int(error.le(-60).sum()),
                                   f'late_{side}': int(error.ge(60).sum())})
                score.append(result)
                if (junction, movement) in [('J2', 'SN'), ('J4', 'SN'), ('J2', 'NE'), ('J2', 'NS')]:
                    marked = fixed.loc[fixed[['cross_error_s_before', 'cross_error_s_after']].abs().ge(60).any(axis=1)]
                    key_vehicles.extend(marked.assign(**identifiers).to_dict(orient='records'))
    for filename, records in [('native_crossings.csv', score), ('native_safety.csv', checks),
                              ('native_large_errors.csv', key_vehicles), ('native_queues.csv', queues)]:
        pd.DataFrame(records).to_csv(output/filename, index=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('names', nargs='+')
    parser.add_argument('--baseline', default=BASELINE)
    arguments = parser.parse_args()
    compare(arguments.output, arguments.names, arguments.baseline)
