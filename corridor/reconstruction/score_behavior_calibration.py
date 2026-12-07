"""Rank behavior trials against seed-matched observations and the current replay."""

import argparse
import json
from pathlib import Path

import pandas as pd

from corridor.reconstruction.replay_trials import REVIEW


OUTPUT = REVIEW.parent/'behavior_calibration_20261201'
BASELINE = 'bay_speed_j2_half'
KEYS = ['vehicle_id','junction','movement']
QUEUE_EDGES = ('N_in','S_in','J4_S_in')


def score(names):
    rows, movements = [], []
    for name in names:
        for run in sorted((REVIEW/'trials'/name).glob('seed*/period*')):
            if not (run/'evaluation.json').exists():
                continue
            base = REVIEW/'trials'/BASELINE/run.parent.name/run.name
            for file in ('corridor.net.xml',f'{run.name}.add.xml'):
                if (base/file).read_bytes() != (run/file).read_bytes():
                    raise ValueError(f'Unmatched configuration for {name}: {file}')
            safety = json.loads((run/'evaluation.json').read_text())['safety']
            accepted = safety['inserted'] == safety['demand'] and not any(
                safety[key] for key in ('collisions','teleports','sumo_errors'))
            values = [pd.read_csv(path/'paired_stopline_crossings.csv')[KEYS+['cross_error_s']]
                      for path in (base,run)]
            paired = values[0].merge(values[1],on=KEYS,validate='one_to_one',suffixes=('_base','_trial'))
            coverage = paired[['cross_error_s_base','cross_error_s_trial']].notna().mean()
            common = paired.dropna()
            error = common[['cross_error_s_base','cross_error_s_trial']].abs()
            old_mae,new_mae = error.mean()
            queue = [pd.read_csv(path/'queues.csv').set_index('approach_edge')
                     .loc[list(QUEUE_EDGES),'observed_lifetime_stop_count_mae'].mean() for path in (base,run)]
            queue_old,queue_new = queue
            record = dict(trial=name,seed=run.parent.name,period=run.name,pairs=len(common))
            rows.append(dict(**record,**safety,eligible=accepted and coverage.iloc[1]>=coverage.iloc[0]-.01,
                             coverage_before=coverage.iloc[0],coverage_after=coverage.iloc[1],
                             mae_before=old_mae,mae_after=new_mae,queue_before=queue_old,queue_after=queue_new,
                             large_before=int(error.iloc[:,0].ge(60).sum()),large_after=int(error.iloc[:,1].ge(60).sum()),
                             score=.7*new_mae/old_mae+.3*queue_new/queue_old))
            for (junction,movement),g in common.groupby(['junction','movement']):
                e=g[['cross_error_s_base','cross_error_s_trial']].abs()
                movements.append(dict(**{**record,'pairs':len(g)},junction=junction,movement=movement,
                    mae_before=e.iloc[:,0].mean(),mae_after=e.iloc[:,1].mean(),
                    large_before=int(e.iloc[:,0].ge(60).sum()),large_after=int(e.iloc[:,1].ge(60).sum())))
    results=pd.DataFrame(rows)
    results.to_csv(OUTPUT/'run_scores.csv',index=False)
    pd.DataFrame(movements).to_csv(OUTPUT/'movement_scores.csv',index=False)
    summary=results.groupby('trial').agg(runs=('seed','size'),all_eligible=('eligible','all'),
                        mean_score=('score','mean'),worst_score=('score','max')).sort_values('mean_score')
    summary.to_csv(OUTPUT/'ranking.csv')
    print(summary.round(4).to_string())


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trials',nargs='*')
    args=parser.parse_args()
    configurations=json.loads((OUTPUT/'parameters.json').read_text())
    score(args.trials or list(configurations))
