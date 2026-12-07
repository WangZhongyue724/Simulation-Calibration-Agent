"""Plot the five-minute signal program used by the −30 s SUMO scenario."""
from pathlib import Path
import os
import sys

import pandas as pd

from check_queue_releases import OUTPUT, ROOT

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Patch

ROWS = [
    ('东直行／左转 · P3', 7),
    ('西直行 · P4', 17),
    ('北左转 · P1', 4),
    ('南左转 · P5', 14),
    ('北直行 · P6', 1),
    ('南直行 · P2', 11),
    ('东右转', 6),
    ('西右转', 16),
    ('北右转', 0),
    ('南右转', 9),
]
COLORS = {'G': '#137055', 'g': '#41a482', 'y': '#edb94e', 'r': '#e7c8c9'}


def main():
    font_path = Path('C:/Windows/Fonts/msyh.ttc')
    if font_path.exists():
        font_manager.fontManager.addfont(str(font_path))
        plt.rcParams['font.family'] = font_manager.FontProperties(fname=str(font_path)).get_name()
    frame = pd.read_csv(OUTPUT / 'candidate_tls_states_0830_0835.csv')
    fig, ax = plt.subplots(figsize=(13, 6.8), facecolor='#fcfdfd')
    fig.subplots_adjust(left=.19, right=.97, bottom=.19, top=.84)
    for idx, (_, link) in enumerate(ROWS):
        y = idx + (.5 if idx >= 6 else 0)
        for state, color in COLORS.items():
            spans = [
                (row.start_s, row.end_s-row.start_s) for row in frame.itertuples()
                if row.state[link] == state
            ]
            ax.broken_barh(spans, (y-.29, .58), facecolors=color, linewidth=0)
    y_ticks = [idx + (.5 if idx >= 6 else 0) for idx in range(len(ROWS))]
    ax.set_yticks(y_ticks, [label for label, _ in ROWS])
    ax.invert_yaxis()
    ax.set_xlim(0, 300)
    ticks = list(range(0, 301, 30))
    ax.set_xticks(ticks, [f'08:{30+t//60:02}:{t%60:02}' for t in ticks])
    ax.set_axisbelow(True)
    ax.grid(axis='x', color='#dce2e8', linewidth=.7)
    ax.axhline(5.75, color='#dce2e8', linewidth=.7)
    ax.tick_params(axis='both', length=0, pad=9)
    for spine in ax.spines.values():
        spine.set_visible(False)
    fig.text(.05, .93, 'J2 四进口候选信号配时', fontsize=20, weight='bold', color='#172c3b')
    fig.text(.05, .878, '2005 年 6 月 16 日 · 洛杉矶时间 PDT · 周期 100 秒 · RSM 时间减 30 秒',
             fontsize=11, color='#425565')
    fig.legend([Patch(color=COLORS[state]) for state in ('G', 'g', 'y', 'r')],
               ['绿灯', '许可右转', '黄灯', '红灯'], loc='lower left',
               bbox_to_anchor=(.045, .071), ncols=4, frameon=False)
    fig.text(.05, .043, '灯色来自候选 SUMO 程序。右转采用保守放行假设。', fontsize=9, color='#526673')
    fig.savefig(OUTPUT / 'j2_signal_timing_minus30.png', dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    main()
