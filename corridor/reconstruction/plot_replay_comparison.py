"""Plot the selected corridor replay against the recorded observations."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
import numpy as np
import pandas as pd


COLORS = {'实测': '#253b53', '旧版仿真': '#9ca9b7', '当前仿真': '#087c79',
          '当前仿真（在实测首末帧内）': '#b75e17'}
APPROACHES = {'J1_E_in': 'J1 东侧匝道', 'N_in': 'J2 北进口',
              'S_in': 'J2 南进口', 'J3_S_in': 'J3 南进口', 'J4_S_in': 'J4 南进口'}


def bars(ax, labels, series):
    x = np.arange(len(labels))
    width = .76 / len(series)
    for index, (name, values) in enumerate(series.items()):
        pos = x + (index - (len(series) - 1) / 2) * width
        plotted = ax.bar(pos, values, width * .92, color=COLORS[name], label=name)
        ax.bar_label(plotted, fmt='%g', padding=3, fontsize=9)
    ax.set_xticks(x, labels)
    ax.margins(y=.22)
    ax.legend(loc='upper right', frameon=False, fontsize=9)


def plot(root, seed, period, font):
    selection = json.loads((root / 'selected_trial.json').read_text(encoding='utf-8'))
    replay = root / 'trials' / selection['trial'] / f'seed{seed}' / f'period{period}'

    def window(name):
        table = pd.read_csv(root / f'{name}.csv')
        return table.loc[table.seed.eq(seed) & table.period.eq(period)]

    counts = pd.read_csv(replay / 'presence_timeseries.csv')
    x = counts.tick // 100
    counts = counts.groupby(x).mean(numeric_only=True)
    junctions = window('junction_comparison').sort_values('junction')
    queue = window('approach_queue_comparison').set_index('approach_edge').loc[list(APPROACHES)]
    discharge = pd.read_csv(replay / 'paired_stopline_crossings.csv').dropna(
        subset=['observed_s', 'simulated_s'])
    bins = range(0, {1: 1020, 2: 900}[period], 100)
    flow = pd.DataFrame({label: (discharge[column] // 100 * 100).value_counts()
                         .reindex(bins, fill_value=0)
                         for label, column in [('observed', 'observed_s'), ('simulated', 'simulated_s')]})

    with plt.rc_context({'font.family': FontProperties(fname=font).get_name(),
                         'axes.unicode_minus': False, 'axes.spines.top': False,
                         'axes.spines.right': False, 'axes.titleweight': 'bold',
                         'axes.axisbelow': True, 'axes.labelcolor': '#283849',
                         'text.color': '#243449'}):
        fig, axes = plt.subplots(2, 2, figsize=(14, 8.1), layout='constrained')
        fig.set_constrained_layout_pads(w_pad=.18, h_pad=.17)
        interval = {1: '08:28–08:45', 2: '08:45–09:00'}[period]
        fig.suptitle(f'四路口走廊｜第 {period} 段 {interval}｜实测与仿真对比',
                     fontsize=20, fontweight='bold')
        ax = axes[0, 0]
        bars(ax, junctions.junction, {'旧版仿真': junctions.mae_before_s.round(2),
                                      '当前仿真': junctions.mae_after_s.round(2)})
        ax.set(title='过线时间误差｜同车、同路口、同转向', ylabel='平均绝对误差（秒）')
        ax = axes[0, 1]
        bars(ax, list(APPROACHES.values()), {'实测': queue.observed_stop_p95_after,
             '旧版仿真': queue.sim_stop_p95_before, '当前仿真': queue.sim_stop_p95_after})
        ax.set(title='重点进口停车车辆数 P95', ylabel='车辆数（辆）')
        ax = axes[1, 0]
        for name, col in [('实测', 'observed'), ('当前仿真', 'sim_all'),
                          ('当前仿真（在实测首末帧内）', 'sim_within_observed_lifetime')]:
            ax.plot(counts.index * 10 / 60, counts[col], label=name, color=COLORS[name],
                    lw=1.8, ls='--' if '首末帧' in name else '-')
        ax.set(title='全线在场车辆数｜10 秒均值', xlabel='自本段开始（分钟）', ylabel='车辆数（辆）')
        ax.legend(loc='best', frameon=False, fontsize=9)
        ax = axes[1, 1]
        index = np.arange(len(flow))
        for name, col, offset in [('实测', 'observed', -.19), ('当前仿真', 'simulated', .19)]:
            ax.bar(index + offset, flow[col], .36, label=name, color=COLORS[name])
        ax.set_xticks(index, flow.index)
        ax.set(title='四口合计过线事件｜按 100 秒分段', xlabel='分段起点（秒）', ylabel='过线事件数（次）')
        ax.legend(frameon=False, fontsize=9)
        for ax in axes.flat:
            title = ax.get_title()
            ax.set_title('', loc='center')
            ax.set_title(title, loc='left', fontsize=13, pad=12)
            ax.grid(axis='y', color='#dde5ed', linewidth=.7)
        fig.supxlabel(f'种子 {seed}  ·  过线量按可配对的实测记录统计，单车经过多个路口可计多次，末段可能不足 100 秒',
                      fontsize=10)
        target = root / 'figures_20261201'
        target.mkdir(exist_ok=True)
        fig.savefig(target / f'period{period}_comparison.png', dpi=170, facecolor='white')
        plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--font', default='C:/Windows/Fonts/msyh.ttc')
    args = parser.parse_args()
    matplotlib.font_manager.fontManager.addfont(args.font)
    for period in (1, 2):
        plot(args.root, args.seed, period, args.font)
