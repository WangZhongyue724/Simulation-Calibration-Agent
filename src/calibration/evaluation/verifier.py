"""Pair evaluations by seed, quantify regressions and record a promotion verdict."""
import argparse
import json
from pathlib import Path
from statistics import mean, stdev

BEHAVIOR = '5_behavior_calibration'
SAFETY = '4_safety_and_alignment'


def read(path):
    return json.loads(Path(path).read_text('utf-8'))


def matched(base, candidate):
    def index(collection):
        rows = {s['meta']['seed']:s for s in collection}
        if len(rows)!=len(collection) or None in rows:
            raise ValueError('Runs must have unique recorded seeds')
        return rows
    left,right = index(base),index(candidate)
    if not left or left.keys()!=right.keys():
        raise ValueError('Baseline and candidate seeds differ')
    hashes = {s['meta']['protocol_sha256'] for s in [*base,*candidate]}
    observations = {json.dumps(s['meta']['observation_sha256'],sort_keys=True) for s in [*base,*candidate]}
    if len(hashes)!=1 or len(observations)!=1:
        raise ValueError('Protocol or frozen observation hash mismatch')
    policy = base[0]['meta']['verification']
    return left,right,policy


def deltas(left,right,policy):
    output = []
    for seed in sorted(left):
        a,b = left[seed],right[seed]
        x,y = (run['stages'][BEHAVIOR] for run in (a,b))
        old,new = (run['verdict']['total_score'] for run in (a,b))
        output.append(dict(seed=seed,baseline_score=old,candidate_score=new,
                           score_improvement=old-new if old is not None and new is not None else None,
                           objective_deltas={k:y['objectives'][k]-value if value is not None and y['objectives'].get(k) is not None else None
                                             for k,value in x['objectives'].items()},
                           exit_mae_delta_s=y['exit_mae_s']-x['exit_mae_s']
                           if x['exit_mae_s'] is not None and y['exit_mae_s'] is not None else None,
                           coverage_delta=b['stages'][SAFETY]['trajectory_sample_coverage']-
                           a['stages'][SAFETY]['trajectory_sample_coverage'],
                           protected_group_exit_mae_delta_s={
                               group:y['groups'][group]['exit_error']['mae']-x['groups'][group]['exit_error']['mae']
                               if y['groups'].get(group,{}).get('exit_error',{}).get('mae') is not None
                               and x['groups'].get(group,{}).get('exit_error',{}).get('mae') is not None else None
                               for group in policy['protected_groups']}))
    return output


def regression_checks(rows,policy):
    reasons = []
    if any(r['exit_mae_delta_s'] is None or r['exit_mae_delta_s']>policy['max_exit_mae_regression_s'] for r in rows):
        reasons.append('All-vehicle outlet timing exceeds regression limit or is missing')
    if any(r['coverage_delta'] < -policy['max_coverage_drop'] for r in rows):
        reasons.append('Trajectory coverage dropped')
    for group in policy['protected_groups']:
        vals = [r['protected_group_exit_mae_delta_s'][group] for r in rows]
        if any(v is None or v>policy['max_group_regression_s'] for v in vals):
            reasons.append(f'Protected movement regression or missing data: {group}')
    return reasons


def verify(base,candidate,holdout=None):
    left,right,policy = matched(base,candidate)
    rows = deltas(left,right,policy)
    reasons = regression_checks(rows,policy)
    pending = []
    for seed in sorted(left):
        if not right[seed]['verdict']['objective_valid'] or not right[seed]['verdict']['hard_gates_passed']:
            reasons.append(f'Candidate gate/objective failed for seed {seed}')
        if not left[seed]['verdict']['objective_valid']:
            pending.append(f'Baseline has no valid total score for seed {seed}')
    if set(left)!=set(policy['required_seeds']):
        pending.append('Development seed set incomplete')
    improvements = [row['score_improvement'] for row in rows if row['score_improvement'] is not None]
    if improvements and (mean(improvements)<=policy['min_score_improvement'] or min(improvements)<0):
        reasons.append('Paired score improvement fails the frozen threshold or reverses by seed')
    independent = dict(status='pending',per_seed=[])
    if holdout is not None:
        hold_l,hold_r,hold_policy = matched(*holdout)
        a = base[0]['meta']['observation']
        b = next(iter(hold_l.values()))['meta']['observation']
        windows = [tuple(d['origin_unix_ms']+1000*t for t in d['time_window_s']) for d in (a,b)]
        if (b['role']!='independent_holdout' or a['dataset_id']==b['dataset_id'] or
                max(w[0] for w in windows)<min(w[1] for w in windows) or
                base[0]['meta']['observation_sha256']==next(iter(hold_l.values()))['meta']['observation_sha256']):
            raise ValueError('Validation requires a distinct, non-overlapping frozen observation window')
        if candidate[0]['objective']['rules']!=next(iter(hold_r.values()))['objective']['rules']:
            raise ValueError('Holdout objective definition differs')
        independent['per_seed'] = deltas(hold_l,hold_r,policy)
        checks = regression_checks(independent['per_seed'],policy)
        hold_improvements = [row['score_improvement'] for row in independent['per_seed']]
        if any(v is None or v<0 for v in hold_improvements):
            checks.append('Holdout score is invalid or regresses')
        complete = set(hold_l)==set(hold_policy['required_seeds'])
        if not complete:
            pending.append('Holdout seed set incomplete')
        independent['status'] = 'reject' if checks else ('pass' if complete else 'pending')
        reasons.extend('Holdout: '+reason for reason in checks)
    elif policy['require_independent_holdout']:
        pending.append('Independent holdout not evaluated')
    def distribution(values):
        usable = [value for value in values if value is not None]
        return dict(n=len(usable),mean=mean(usable) if usable else None,
                    sample_sd=stdev(usable) if len(usable)>1 else None,
                    range=[min(usable),max(usable)] if usable else None)

    return dict(protocol_sha256=base[0]['meta']['protocol_sha256'],
                decision='reject' if reasons else 'pending' if pending else 'accept',
                reasons=reasons,pending=pending,per_seed=rows,independent_validation=independent,
                mean_score_improvement=mean(improvements) if improvements else None,
                score_improvement_sample_sd=stdev(improvements) if len(improvements)>1 else None,
                paired_diagnostic_deltas={
                    'exit_mae_s':distribution([r['exit_mae_delta_s'] for r in rows]),
                    'coverage':distribution([r['coverage_delta'] for r in rows]),
                    'objectives':{k:distribution([r['objective_deltas'][k] for r in rows])
                                  for k in rows[0]['objective_deltas']},
                    'protected_movements':{group:distribution(
                        [r['protected_group_exit_mae_delta_s'][group] for r in rows])
                        for group in policy['protected_groups']}})


def record(result,out,ledger=None):
    with Path(out).open('x',encoding='utf-8') as stream:
        json.dump(result,stream,indent=2,ensure_ascii=False,allow_nan=False)
    if ledger is not None:
        with Path(ledger).open('a',encoding='utf-8') as stream:
            stream.write(json.dumps(result,ensure_ascii=False,allow_nan=False)+'\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline',nargs='+',required=True)
    parser.add_argument('--candidate',nargs='+',required=True)
    parser.add_argument('--holdout-baseline',nargs='+')
    parser.add_argument('--holdout-candidate',nargs='+')
    parser.add_argument('--output',required=True)
    parser.add_argument('--ledger')
    args = parser.parse_args()
    if bool(args.holdout_baseline)!=bool(args.holdout_candidate):
        parser.error('Both holdout sides are required')
    hold = tuple([read(p) for p in side] for side in (args.holdout_baseline,args.holdout_candidate)) if args.holdout_baseline else None
    result = verify([read(p) for p in args.baseline],[read(p) for p in args.candidate],hold)
    record(result,args.output,args.ledger)
    print(result['decision'])


if __name__=='__main__':
    main()
