"""Compare the four-approach run against the observed cohort at shared gates."""
from pathlib import Path
import argparse
import json

import numpy as np
import pandas as pd

import sys

_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration/evaluation'))

from evaluate import ROOT, crossing, error_stats, interval_stats, read_fcd, sha
from plots import plt

RUN = ROOT / 'outputs/archive/four_approaches_09/sim'
OUTPUT = ROOT / 'outputs/archive/four_approaches_09/eval'
SIDES = {'S': '南进口', 'N': '北进口', 'W': '西进口', 'E': '东进口'}
MODEL_COLORS = {'observed': '#245477', 'simulated': '#c66724'}
METRICS = {
    'request_to_exit_s': '输入请求至出口的耗时（秒）',
    'stopped_time_s': '低速停车时间（秒）',
    'mean_speed_m_s': '区间平均速度（米/秒）',
}
HORIZON = 420


def gate(spec):
    return dict(zip(('axis', 'value', 'sign', 'lateral_min', 'lateral_max'), spec))


def extract_pair(run, meta):
    cohort = pd.read_csv(run / 'complete_cohort.csv')
    plan = pd.read_csv(run / 'input_state_audit.csv').set_index('trajectory')
    raw = pd.read_csv(run / 'post_entry_observed_trajectories.csv')
    raw['t'] = (raw.global_time - meta['simulation_time_origin_unix_ms']) / 1000
    raw['speed'] = raw.v_vel * .3048
    sim, _ = read_fcd(run / 'simulation.fcd.xml')
    groups = {name: frame.sort_values('t').groupby('trajectory') for name, frame in
              [('observed', raw), ('simulated', sim)]}
    simulated_ids = set(groups['simulated'].groups)
    observed_ids = set(groups['observed'].groups)
    if set(cohort.trajectory) != observed_ids or set(cohort.trajectory) != simulated_ids:
        raise ValueError('Input and trajectory IDs differ from the scenario cohort')
    south_gates = {side: gate(spec) for side, *spec in meta['legacy_south_exit_gates']}
    teleport = {vehicle for _, vehicle in meta['simulation_checks']['teleport_events']}
    collisions = {vehicle for _, vehicle in meta['simulation_checks']['collision_events']}
    rows = []
    for car in cohort.itertuples():
        ident = car.trajectory
        state = plan.loc[ident]
        start = float(state.input_time_s)
        spec = south_gates[car.exit_side] if car.approach == 'S' else gate(meta['gates'][car.exit_side]['exit'])
        row = {
            'trajectory': ident, 'approach': car.approach, 'exit_side': car.exit_side,
            'movement': car.movement, 'input_source': car.input_source, 'placement': state.placement,
            'input_request_s': start, 'actual_simulated_insertion_s': state.actual_input_time_s,
            'insertion_delay_s': state.insertion_delay_s, 'insertion_position_error_m': state.position_error_m,
            'exit_gate_axis': spec['axis'], 'exit_gate_coordinate_m': spec['value'],
            'teleport': ident in teleport, 'collision': ident in collisions,
        }
        for name, group in groups.items():
            samples = group.get_group(ident)
            end = crossing(samples, spec, start=start)
            if end is None or not start < end <= HORIZON:
                row[name+'_status'] = 'missing_exit'
                continue
            row[name+'_exit_s'] = end
            row[name+'_request_to_exit_s'] = end - start
            if ident in teleport:
                row[name+'_status'] = 'teleport'
                continue
            if state.placement != 'exact_snapshot':
                row[name+'_status'] = state.placement
                continue
            relevant = samples[samples.t.between(start-1e-7, end+.100001)]
            gaps = np.diff(relevant.t)
            if len(relevant) < 2 or np.any((gaps <= 0) | (gaps > .100001)):
                row[name+'_status'] = 'sample_gap'
                continue
            stats = interval_stats(relevant.t, relevant.speed, start, end)
            row.update({name+'_'+metric: value for metric, value in stats.items()})
            row[name+'_status'] = 'aligned'
        row['valid_time_pair'] = (not row['teleport'] and
                                  all(side+'_exit_s' in row for side in groups))
        row['valid_motion_pair'] = all(row.get(side+'_status') == 'aligned' for side in groups)
        rows.append(row)
    return pd.DataFrame(rows)


def summarize(pairs):
    rows = []
    for approach in ['all', *SIDES]:
        cars = pairs if approach == 'all' else pairs[pairs.approach == approach]
        for metric in METRICS:
            eligible = 'valid_time_pair' if metric == 'request_to_exit_s' else 'valid_motion_pair'
            placements = ('all', 'exact_snapshot', 'checked_upstream')
            if 'initial_lane_anchor' in pairs.placement.values:
                placements += ('initial_lane_anchor',)
            for placement in placements if metric == 'request_to_exit_s' else ('exact_snapshot',):
                cohort = cars if placement == 'all' else cars[cars.placement == placement]
                group = cohort[cohort[eligible]]
                a, b = (group[name+'_'+metric] for name in MODEL_COLORS)
                stats = error_stats(a, b)
                rows.append({
                    'approach': approach, 'metric': metric, 'placement': placement, 'expected_n': len(cohort),
                    'observed_median': a.median(), 'simulated_median': b.median(), 'median_error': (b-a).median(),
                    **stats,
                })
    return pd.DataFrame(rows)


def count_outputs(pairs, output):
    bins = np.arange(0, HORIZON+30, 30)
    rows, curves, groups = [], [], []
    for side in ['all', *SIDES]:
        cars = pairs if side == 'all' else pairs[pairs.approach == side]
        values = {source: cars[source+'_exit_s'].dropna().to_numpy() for source in MODEL_COLORS}
        counts = {source: np.histogram(t, bins)[0] for source, t in values.items()}
        for start, end, obs, sim in zip(bins, bins[1:], counts['observed'], counts['simulated']):
            rows.append(dict(approach=side, start_s=start, end_s=end, observed=obs, simulated=sim, error=sim-obs))
        for second in range(HORIZON+1):
            curves.append(dict(approach=side, t_s=second,
                               **{source: int((t <= second).sum()) for source, t in values.items()}))
        a = counts['observed']
        b = counts['simulated']
        # Exclude jointly empty bins only when summarizing error across time.
        active = (a+b)>0
        gaps = [abs(int((values['simulated']<=t).sum())-int((values['observed']<=t).sum()))
                for t in range(HORIZON+1)]
        groups.append(dict(approach=side, cohort=len(cars), observed_exits=int(a.sum()),
                           simulated_exits=int(b.sum()), active_bins=int(active.sum()),
                           active_bin_mae=float(np.abs(b[active]-a[active]).mean()),
                           max_cumulative_gap=max(gaps), max_gap_first_s=int(np.argmax(gaps))))
    for name, data in [('exit_counts_30s', rows), ('cumulative_exit_counts', curves), ('exit_count_metrics', groups)]:
        pd.DataFrame(data).to_csv(output / f'{name}.csv', index=False, encoding='utf-8-sig')
    return pd.DataFrame(rows), pd.DataFrame(curves)


def save(fig, path):
    fig.savefig(path, dpi=150, bbox_inches='tight', facecolor='white')
    plt.close(fig)


def plot_counts(frame, output, cumulative):
    fig, axes = plt.subplots(2, 2, figsize=(12, 6.2), sharex=True, layout='constrained')
    for ax, (side, label) in zip(axes.flat, SIDES.items()):
        g = frame[frame.approach == side]
        for idx, (source, color) in enumerate(MODEL_COLORS.items()):
            display = ('实测', 'SUMO')[idx]
            if cumulative:
                ax.step(g.t_s, g[source], where='post', color=color, lw=2, label=display)
            else:
                ax.bar(g.start_s+1+idx*14, g[source], width=13, align='edge', color=color, label=display)
        ax.set_title(label, loc='left')
        ax.grid(axis='y', alpha=.25)
        ax.set_xlim(0, HORIZON)
        ax.set_xticks(range(0, HORIZON+1, 60), [f'08:{30+t//60:02d}' for t in range(0, HORIZON+1, 60)])
    axes[0, 0].legend(loc='upper left', frameon=False)
    fig.suptitle('按来向汇总的累计驶出车辆' if cumulative else '按来向汇总的每 30 秒驶出车辆', fontsize=15)
    fig.supxlabel('洛杉矶当地时间（PDT）')
    fig.supylabel('车辆数')
    save(fig, output / ('01_cumulative_exits.png' if cumulative else '02_exit_counts_30s.png'))


def plot_pairs(pairs, output):
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.6), layout='constrained')
    rng = np.random.default_rng(42)
    for ax, (metric, label) in zip(axes, METRICS.items()):
        eligible = 'valid_time_pair' if metric == 'request_to_exit_s' else 'valid_motion_pair'
        for idx, (side, name) in enumerate(SIDES.items()):
            group = pairs[(pairs.approach == side) & pairs[eligible]]
            error = group['simulated_'+metric] - group['observed_'+metric]
            if len(error):
                ax.scatter(error, idx+rng.uniform(-.15, .15, len(error)), s=11,
                           alpha=.45, color='#386783', linewidth=0)
                ax.plot(error.median(), idx, marker='D', ms=6, color='#c66724')
            ax.text(.98, idx+.27, f'n={len(error)}', ha='right', va='center',
                    transform=ax.get_yaxis_transform(), fontsize=8, color='#506375')
        ax.set_yticks(range(4), SIDES.values())
        ax.set_ylim(3.55, -.5)
        ax.axvline(0, color='#777', linewidth=1)
        ax.grid(axis='x', alpha=.22)
        ax.set_title(label)
    fig.suptitle('逐车差值（SUMO 减实测），橙色菱形为中位数', fontsize=15)
    save(fig, output / '03_paired_errors.png')


def plot_insertion(pairs, output):
    group = pairs[pairs.placement == 'checked_upstream']
    fig, ax = plt.subplots(figsize=(8.5, 3.8), layout='constrained')
    for side in SIDES:
        rows = group[group.approach == side]
        if len(rows):
            ax.scatter(rows.insertion_delay_s, rows.insertion_position_error_m,
                       label=f'{SIDES[side]}（{len(rows)} 辆）', alpha=.72)
    ax.set_title('安全插入造成的位置变化与等待', loc='left', fontsize=15)
    ax.set_xlabel('实际插入时刻减输入请求时刻（秒）')
    ax.set_ylabel('实际插入位置与实测位置距离（米）')
    ax.grid(alpha=.25)
    ax.legend(frameon=False)
    save(fig, output / '04_insertion_diagnostics.png')


def plot_north_left(pairs, output):
    north_left = pairs[(pairs.approach == 'N') & (pairs.exit_side == 'E') & pairs.valid_time_pair]
    a, b = north_left.observed_exit_s, north_left.simulated_exit_s
    far = (b-a).abs()>=70
    fig, ax = plt.subplots(figsize=(7.2, 6.3), layout='constrained')
    ax.plot([0, HORIZON], [0, HORIZON], color='#586778', lw=1, label='同步驶出')
    for shift in (-100, 100):
        ax.plot([0, HORIZON], [shift, HORIZON+shift], ls='--', color='#b0b7bc',
                label='相差一个 100 秒周期' if shift==100 else None)
    ax.scatter(a[~far], b[~far], s=23, color=MODEL_COLORS['observed'], label='时差小于 70 秒')
    ax.scatter(a[far], b[far], s=28, color=MODEL_COLORS['simulated'], label='时差达到 70 秒')
    for i in ((b-a).idxmin(), (b-a).idxmax()):
        ax.annotate(north_left.at[i,'trajectory'], (a[i],b[i]), xytext=(6,8),
                    textcoords='offset points', fontsize=9)
    ax.set(xlabel='实测驶出时刻（距 08:30:00，秒）', ylabel='SUMO 驶出时刻（秒）',
           xlim=(0, HORIZON), ylim=(0, HORIZON), aspect='equal')
    ax.set_title('北进口左转驶出时刻逐车对比', loc='left', fontsize=15)
    ax.legend(loc='upper left', frameon=False, fontsize=9)
    ax.grid(alpha=.22)
    save(fig, output / '05_north_left_exit_timing.png')


def plot_initial_mapping(comparison, output):
    fig, axes = plt.subplots(1, len(comparison), figsize=(10.5, 3.4), sharex=True, layout='constrained')
    series = [('observed', '实测', '#245477'), ('baseline', '09 版', '#8a99a5'), ('trial', '修复版', '#c66724')]
    for ax, vehicle in zip(np.atleast_1d(axes), comparison.itertuples()):
        for y, (source, label, color) in enumerate(series):
            start, end = (getattr(vehicle, f'{source}_{event}_s') for event in ('motion', 'exit'))
            ax.plot([0,start], [y,y], color=color, lw=2, ls=':')
            ax.plot([start,end], [y,y], color=color, lw=2, marker='o', ms=5)
        ax.set_yticks(range(len(series)), [label for _, label, _ in series])
        ax.invert_yaxis()
        ax.set_title(vehicle.trajectory, loc='left')
        ax.set_xlabel('距 08:30:00 的秒数')
        ax.grid(axis='x', alpha=.25)
    fig.suptitle('初始车道修正前后的起步与驶出时刻', fontsize=15)
    save(fig, output / '06_initial_lane_comparison.png')


def main(run, output):
    output.mkdir(parents=True, exist_ok=True)
    meta = json.loads((run / 'manifest.json').read_text('utf-8'))
    pairs = extract_pair(run, meta)
    pairs.to_csv(output / 'per_vehicle.csv', index=False, float_format='%.4f', encoding='utf-8-sig')
    summarize(pairs).to_csv(output / 'paired_metrics.csv', index=False, float_format='%.4f', encoding='utf-8-sig')
    movements = []
    for (approach, movement), sample in pairs.groupby(['approach', 'movement']):
        valid = sample[sample.valid_time_pair]
        a, b = valid.observed_request_to_exit_s, valid.simulated_request_to_exit_s
        movements.append(dict(approach=approach, movement=movement, expected_n=len(sample),
                              median_error=(b-a).median(), large_errors_n=int(((b-a).abs()>=70).sum()),
                              **error_stats(a, b)))
    pd.DataFrame(movements).to_csv(output / 'movement_metrics.csv', index=False,
                                    float_format='%.4f', encoding='utf-8-sig')
    bins, curves = count_outputs(pairs, output)
    plot_counts(curves, output, cumulative=True)
    plot_counts(bins, output, cumulative=False)
    plot_pairs(pairs, output)
    plot_insertion(pairs, output)
    plot_north_left(pairs, output)
    mapping = output / 'initial_lane_anchor_comparison.csv'
    if meta['simulation_checks'].get('initial_lane_anchors') and mapping.exists():
        plot_initial_mapping(pd.read_csv(mapping), output)
    manifest = {
        'scenario': str(run.relative_to(ROOT)), 'cohort': len(pairs), 'horizon_s': HORIZON,
        'teleported': pairs.loc[pairs.teleport, 'trajectory'].tolist(),
        'exit_count_scope': 'All detected route-specific exit crossings, including events after teleports if recorded',
        'time_error_scope': 'Recorded exit in both data sets, excluding teleported IDs; includes insertion delay',
        'motion_error_scope': 'Exact input placement, recorded exit, consecutive samples in both runs, excluding teleported IDs',
        'sources_sha256': {name: sha(run / name) for name in (
            'complete_cohort.csv', 'input_state_audit.csv', 'post_entry_observed_trajectories.csv',
            'simulation.fcd.xml', 'candidate_tls_timeline.csv', 'manifest.json')},
    }
    (output / 'evaluation_manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    print(f'Compared {len(pairs)} vehicles. Valid time pairs: {pairs.valid_time_pair.sum()}; '
          f'valid motion pairs: {pairs.valid_motion_pair.sum()}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, default=RUN)
    parser.add_argument('--output', type=Path, default=OUTPUT)
    args = parser.parse_args()
    main(args.run.resolve(), args.output.resolve())
