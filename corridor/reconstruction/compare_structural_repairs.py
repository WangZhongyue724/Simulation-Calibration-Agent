"""Compare structural candidates with the accepted baseline on common crossings."""

import json
from pathlib import Path

import pandas as pd

from corridor.reconstruction.replay_trials import REVIEW


OUTPUT = Path('corridor/review/precalibration_20261201')
BASELINE = 'bay_speed_j2_half'
KEYS = ['vehicle_id','junction','movement']


def compare():
    configurations = json.loads((OUTPUT/'structural_repairs.json').read_text(encoding='utf-8'))
    scores, safety, queues = [], [], []
    for name in configurations:
        for run in sorted((REVIEW/'trials'/name).glob('seed*/period*')):
            if not (run/'evaluation.json').exists():
                continue
            seed = int(run.parent.name.removeprefix('seed'))
            period = int(run.name.removeprefix('period'))
            base = REVIEW/'trials'/BASELINE/run.parent.name/run.name
            if (run/f'{run.name}.add.xml').read_bytes() != (base/f'{run.name}.add.xml').read_bytes():
                raise ValueError(f'{name} did not hold the signal program fixed')
            base_cross, trial_cross = (pd.read_csv(p/'paired_stopline_crossings.csv')
                                       for p in (base,run))
            matched = base_cross[KEYS+['cross_error_s']].merge(
                trial_cross[KEYS+['cross_error_s']],on=KEYS,validate='one_to_one',
                suffixes=('_before','_after'))
            for (junction,movement), cohort in matched.groupby(['junction','movement']):
                common = cohort.dropna()
                old, new = (common[f'cross_error_s_{v}'].abs() for v in ('before','after'))
                scores.append(dict(trial=name,seed=seed,period=period,junction=junction,movement=movement,
                                   observed=len(cohort),common_pairs=len(common),
                                   paired_before=cohort.cross_error_s_before.count(),
                                   paired_after=cohort.cross_error_s_after.count(),
                                   mae_before_s=old.mean(),mae_after_s=new.mean(),
                                   at_least_60_before=old.ge(60).sum(),at_least_60_after=new.ge(60).sum()))
            metrics = json.loads((run/'evaluation.json').read_text(encoding='utf-8'))
            safety.append(dict(trial=name,seed=seed,period=period,**metrics['safety']))
            base_q, trial_q = (pd.read_csv(p/'queues.csv') for p in (base,run))
            queues.append(base_q.merge(trial_q,on=['junction','approach_edge'],validate='one_to_one',
                                       suffixes=('_before','_after')).assign(trial=name,seed=seed,period=period))
    pd.DataFrame(scores).to_csv(OUTPUT/'structural_fixed_pairs.csv',index=False)
    pd.DataFrame(safety).to_csv(OUTPUT/'structural_safety.csv',index=False)
    pd.concat(queues,ignore_index=True).to_csv(OUTPUT/'structural_queue_comparison.csv',index=False)


if __name__ == '__main__':
    compare()
