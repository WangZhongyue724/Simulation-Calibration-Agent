"""Run a small J2 scan, Gaussian-process expected-improvement BO, and seed checks."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path

import numpy as np
import pandas as pd

if __package__:
    from .j2_evaluator import ROOT, evaluate, protocol, dump
else:
    from j2_evaluator import ROOT, evaluate, protocol, dump

ACTIVE = ('tau', 'lcStrategic')
DEFAULT_OUTPUT = ROOT / 'outputs/experiments/j2_calibration_v2/eval'


def matern52(a, b, length=.35):
    r = np.sqrt(5) * np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2) / length
    return (1 + r + r*r/3) * np.exp(-r)


def propose(valid, attempted, bounds, candidates, active=ACTIVE):
    """Minimize using a Matérn GP posterior and the expected-improvement acquisition."""
    low, high = bounds.T
    spread = high - low
    x = (np.array([[row['parameters'][name] for name in active] for row in valid])-low)/spread
    y = np.array([row['objective'] for row in valid])
    standardized = (y-y.mean())/max(float(y.std()), 1e-8)
    cholesky = np.linalg.cholesky(matern52(x, x) + np.eye(len(x))*1e-5)
    cross = matern52(x, candidates)
    mean = cross.T @ np.linalg.solve(cholesky.T, np.linalg.solve(cholesky, standardized))
    sd = np.sqrt(np.maximum(1-np.square(np.linalg.solve(cholesky, cross)).sum(axis=0), 1e-12))
    improvement = standardized.min() - mean - .01
    z = improvement/sd
    cdf = np.fromiter((.5*math.erfc(-value/math.sqrt(2)) for value in z), float)
    ei = improvement*cdf + sd*np.exp(-z*z/2)/math.sqrt(2*math.pi)
    visited = (np.array([[row['parameters'][name] for name in active] for row in attempted])-low)/spread
    ei[np.linalg.norm(visited[:, None, :]-candidates[None, :, :], axis=2).min(axis=0) < .015] = -np.inf
    if not np.isfinite(ei).any():
        raise ValueError('Candidate pool has no fresh points')
    return dict(zip(active, map(float, low + candidates[ei.argmax()] * spread)))


def summary_row(stage, row):
    diag = row['diagnostics']
    return dict(stage=stage, seed=row['seed'], valid=row['valid'], objective=row['objective'],
                **{name: row['parameters'][name] for name in ACTIVE}, **row['metrics'],
                left_exit_mae_s=diag.get('left_exit_mae_s'), all_exit_mae_s=diag.get('all_exit_mae_s'),
                left_ge70=(diag.get('left_early_70', 0) + diag.get('left_late_70', 0)) if row['valid'] else None,
                north_insertions_delayed=diag.get('north_insertions_delayed'),
                error=diag.get('error'), run_directory=row['output_directory'])


def mean_results(rows):
    if not all(row['valid'] for row in rows):
        return None
    return dict(objective=float(np.mean([row['objective'] for row in rows])),
                **{name: float(np.mean([row['metrics'][name] for row in rows])) for name in rows[0]['metrics']},
                **{name: float(np.mean([row['diagnostics'][name] for row in rows]))
                   for name in ('left_exit_mae_s', 'all_exit_mae_s', 'north_insertions_delayed')},
                left_ge70=float(np.mean([row['diagnostics']['left_early_70'] +
                                         row['diagnostics']['left_late_70'] for row in rows])))


def plot_budget(history, validation, output):
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parent / 'evaluation'))
    from plots import plt
    fig, (ax, holdout) = plt.subplots(1, 2, figsize=(11, 4.4), layout='constrained',
                                      gridspec_kw={'width_ratios': [2, 1]})
    points = history.objective.astype(float)
    ax.step(history.budget, points.fillna(np.inf).cummin().replace(np.inf, np.nan),
            where='post', color='#245477', label='截至该预算的最低误差')
    for stage, label, color in [('baseline', '初始参数', '#4c515e'), ('scan', '小规模扫描', '#c07430'),
                                ('bo', '贝叶斯优化', '#268475')]:
        rows = history[history.stage == stage]
        ax.scatter(rows.budget, rows.objective, color=color, s=28, label=label)
    ax.set(xlabel='累计 SUMO 调用次数', ylabel='加权标准化误差 J（越低越好）', title='搜索预算与误差 · 种子 42')
    ax.set_xticks(history.budget)
    ax.legend(frameon=False, fontsize=8)
    ax.grid(axis='y', alpha=.25)
    colors = ('#245477', '#ae5d32')
    for (seed, rows), color in zip(validation.groupby('seed'), colors):
        pair = rows.set_index('stage').objective.reindex(['baseline_check', 'candidate_check'])
        holdout.plot([0, 1], pair, color=color, marker='o', label=f'种子 {seed}')
    holdout.set_xticks([0, 1], ['标定前', '搜索候选'])
    holdout.set(title='新增种子复核', ylabel='加权标准化误差 J')
    holdout.grid(axis='y', alpha=.25)
    holdout.legend(frameon=False, fontsize=8)
    fig.savefig(output / 'budget_error.png', dpi=160)
    plt.close(fig)


def search(output, bo_steps, baseline_result=None):
    rules, _ = protocol()
    bounds = np.array([rules['parameters'][name]['bounds'] for name in ACTIVE], float)
    seed = rules['pilot_seed']
    defaults = {name: rules['parameters'][name]['default'] for name in ACTIVE}
    scan = [{**defaults, name: float(end)} for name, range_ in zip(ACTIVE, bounds) for end in range_]
    output.mkdir(parents=True, exist_ok=True)

    def call(point, seed_value=seed):
        return evaluate(point, seed_value, output_root=output/'runs')

    baseline = json.loads(baseline_result.read_text('utf-8')) if baseline_result else call(defaults)
    if (not baseline['valid'] or baseline['seed'] != seed or
            any(baseline['parameters'][name] != spec['default'] for name, spec in rules['parameters'].items())):
        raise ValueError(f'Invalid baseline: {baseline["diagnostics"]}')
    from j2_evaluator import PROTOCOL, sha
    if baseline['protocol_sha256'] != sha(PROTOCOL):
        raise ValueError('Baseline protocol differs from current protocol')
    with ThreadPoolExecutor(max_workers=3) as executor:
        scanned = list(executor.map(call, scan))
    trials = [baseline, *scanned]
    stages = ['baseline', *(['scan']*len(scanned))]

    def write_history():
        history = pd.DataFrame([dict(budget=i, **summary_row(stage, row))
                                for i, (stage, row) in enumerate(zip(stages, trials), 1)])
        history['best_objective'] = history.objective.fillna(np.inf).cummin().replace(np.inf, np.nan)
        history.to_csv(output/'budget_error.csv', index=False)
        return history

    write_history()
    grid = np.linspace(0, 1, 45)
    candidates = np.array([(x, y) for x in grid for y in grid])
    for _ in range(bo_steps):
        valid = [row for row in trials if row['valid']]
        if len(valid) < 2:
            raise ValueError('Not enough valid scan runs for BO')
        point = propose(valid, trials, bounds, candidates)
        result = call(point)
        trials.append(result)
        stages.append('bo')
        write_history()
        print('BO', len(trials), point, result['objective'], flush=True)
    best = min((row for row in trials[1:] if row['valid']), key=lambda row: row['objective'])
    new_seeds = [item for item in rules['seeds'] if item != seed]
    with ThreadPoolExecutor(max_workers=3) as executor:
        baseline_checks = list(executor.map(lambda s: call(defaults, s), new_seeds))
        candidate_checks = list(executor.map(lambda s: call(best['parameters'], s), new_seeds))
    validation_rows = [summary_row(label, row) for label, runs in
                       [('baseline_check', baseline_checks), ('candidate_check', candidate_checks)] for row in runs]
    validation = pd.DataFrame(validation_rows)
    validation.to_csv(output/'seed_validation.csv', index=False)
    before = mean_results([baseline, *baseline_checks])
    after = mean_results([best, *candidate_checks])
    hold_before = mean_results(baseline_checks)
    hold_after = mean_results(candidate_checks)
    accepted = (before is not None and after is not None and hold_before is not None and hold_after is not None
                and hold_after['objective'] < hold_before['objective'] and after['objective'] < before['objective']
                and after['left_ge70'] <= before['left_ge70'])
    report = dict(protocol_sha256=baseline['protocol_sha256'], search_budget=len(trials),
                  validation_budget=len(validation), baseline=baseline, candidate=best, accepted=accepted,
                  baseline_mean=before, candidate_mean=after, baseline_new_seeds=hold_before,
                  candidate_new_seeds=hold_after, validation_seeds=new_seeds)
    dump(output/'calibration_result.json', report)
    plot_budget(write_history(), validation, output)
    print(json.dumps({key: report[key] for key in ('search_budget', 'accepted', 'baseline_mean', 'candidate_mean')},
                     indent=2, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument('--bo-steps', type=int, default=4)
    parser.add_argument('--baseline-result', type=Path)
    args = parser.parse_args()
    if args.bo_steps < 1:
        parser.error('--bo-steps must be positive')
    search(args.output.resolve(), args.bo_steps, args.baseline_result)
