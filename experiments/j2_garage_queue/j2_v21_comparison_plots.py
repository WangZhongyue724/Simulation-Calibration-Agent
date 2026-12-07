"""Render the current J2 comparison using the extracted evaluation data."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

OUT = Path(__file__).resolve().parents[2] / 'outputs/experiments/j2_west_garage/eval/traffic_comparison'
SEEDS = (42, 43, 44)
SIDES = {'N': '北进口', 'S': '南进口', 'W': '西进口', 'E': '东进口'}
OBS, SIM = '#195d92', '#b84c2b'
FIGURES = []


def read(name):
    with (OUT / name).open(encoding='utf-8', newline='') as file:
        return list(csv.DictReader(file))


def figures(title, note):
    fig, axes = plt.subplots(2, 2, figsize=(11.6, 6.7), layout='constrained')
    fig.suptitle(title, x=.045, ha='left', fontweight='bold', fontsize=18)
    fig.supxlabel(note, fontsize=9, color='#505960')
    for ax in axes.flat:
        ax.grid(axis='y', alpha=.24)
        ax.set_axisbelow(True)
    return fig, axes.flat


def save(fig, name, title):
    fig.savefig(OUT / name, dpi=155, facecolor='white')
    plt.close(fig)
    FIGURES.append((name, title))


def clock(ax, times):
    ax.set_xticks(times, [f'08:{30 + int(t)//60:02d}:{int(t)%60:02d}' for t in times])
    ax.tick_params(axis='x', labelsize=8)


def time_series(ax, times, obs, sim, step=True):
    center = sim.mean(axis=0)
    style = 'steps-post' if step else 'default'
    ax.plot(times, obs, color=OBS, drawstyle=style, lw=2, label='实测')
    ax.plot(times, center, color=SIM, drawstyle=style, lw=1.8, ls='--', label='SUMO 三种子均值')
    ax.fill_between(times, sim.min(axis=0), sim.max(axis=0),
                    step='post' if step else None, color=SIM, alpha=.2, label='SUMO 最小至最大')
    ax.set_xlim(times[0], times[-1])


def numeric(rows, key):
    return np.array([float(row[key]) if row[key] else np.nan for row in rows])


def plot_flows(groups, cumulative):
    title = '四进口累计驶出量' if cumulative else '四进口每 30 秒驶出量'
    fig, axes = figures(title, '按车辆来向分组，在对应出口断面计数｜当地时间 PDT')
    times = np.arange(421)
    bins = np.arange(0, 421, 30)
    for (side, label), ax in zip(SIDES.items(), axes):
        count = len(groups[42][side])
        observed = numeric(groups[42][side], 'obs_exit_s')
        sim = [numeric(groups[seed][side], 'sim_exit_s') for seed in SEEDS]
        if cumulative:
            curve = lambda values: np.searchsorted(np.sort(values), times, side='right')
            time_series(ax, times, curve(observed), np.array([curve(values) for values in sim]))
        else:
            obs_count = np.histogram(observed, bins)[0]
            sims = np.array([np.histogram(values, bins)[0] for values in sim])
            avg = sims.mean(axis=0)
            ax.bar(bins[:-1] + 7, obs_count, width=11, color=OBS, label='实测')
            ax.bar(bins[:-1] + 21, avg, width=11, color=SIM, label='SUMO 三种子均值',
                   yerr=[avg-sims.min(axis=0), sims.max(axis=0)-avg], capsize=2)
            ax.set_xlim(0, 420)
        ax.set_title(f'{label} · {count} 辆', loc='left')
        ax.set_ylabel('车辆数')
        clock(ax, range(0, 421, 60))
    fig.axes[0].legend(frameon=False, fontsize=8, loc='upper left')
    name = '01_cumulative_flow.png' if cumulative else '02_flow_30s.png'
    save(fig, name, title)


def compare_intervals(ax, samples, labels):
    for offset, data, color, name in [(-.14, samples[0], OBS, '实测'),
                                      (.14, samples[1], SIM, 'SUMO 种子 42')]:
        quartiles = np.array([np.percentile(values, [25, 50, 75]) for values in data]).T
        low, med, high = quartiles
        ax.errorbar(np.arange(len(data)) + offset, med, yerr=[med-low, high-med],
                    fmt='o', capsize=4, color=color, label=name)
    ax.set_xticks(range(len(labels)), labels)
    ax.set_xlim(-.55, len(labels)-.45)


def plot_motion(groups, travel):
    title = '区间耗时、速度和停车时间'
    fig, axes = figures(title, '点为中位数，线段为第 25–75 百分位｜n 为该图的实测与仿真配对车辆数')
    for ax, (key, label, unit) in zip(axes, [
        ('request_to_exit_s', '从输入请求到驶出', '秒'),
        ('mean_speed_m_s', '区间平均速度', '米/秒'),
        ('stopped_time_s', '区间累计停车时间', '秒'),
    ]):
        samples = [[], []]
        labels = []
        for side, name in SIDES.items():
            rows = groups[42][side]
            obs, sim = (numeric(rows, f'{source}_{key}') for source in ('obs', 'sim'))
            valid = np.isfinite(obs) & np.isfinite(sim)
            samples[0].append(obs[valid])
            samples[1].append(sim[valid])
            labels.append(f'{name}\nn={valid.sum()}')
        compare_intervals(ax, samples, labels)
        ax.set_title(label, loc='left')
        ax.set_ylabel(unit)
    fig.axes[0].legend(frameon=False, fontsize=8)
    ax = fig.axes[3]
    samples = [[], []]
    labels = []
    for group, label in [('N_to_E', '北左转'), ('N_to_S', '北直行'), ('S_to_N', '南直行')]:
        rows = [row for row in travel if row['group'] == group]
        for sample, source in zip(samples, ('observed', 'simulated')):
            sample.append(numeric(rows, f'{source}_time_s'))
        labels.append(f'{label}\nn={len(rows)}')
    compare_intervals(ax, samples, labels)
    ax.set_title('共用入界至出口断面行程时间', loc='left')
    ax.set_ylabel('秒')
    save(fig, '03_travel_speed_stops.png', title)


def plot_north():
    title = '北左转两条车道的排队与放行'
    fig, axes = figures(title, '排队统计停车线至车库下游的连续停车队列｜放行统计同一断面的累计通过量')
    tables = [read(f'seed{seed}/queue_discharge.csv') for seed in SEEDS]
    times = numeric(tables[0], 'time_s')
    for ax, (metric, label, lane) in zip(axes, [
        (metric, label, lane) for metric, label in [('queue', '连续排队'), ('discharge', '累计放行')]
        for lane in (11, 12)
    ]):
        obs = numeric(tables[0], f'observed_{metric}_lane{lane}')
        sim = np.array([numeric(table, f'simulated_{metric}_lane{lane}') for table in tables])
        time_series(ax, times, obs, sim)
        ax.set_ylabel('车辆数')
        ax.set_title(f'{lane} 号道 · {label}', loc='left')
        clock(ax, range(1, 360, 60))
    fig.axes[0].legend(frameon=False, fontsize=8)
    save(fig, '04_north_queue_discharge.png', title)


def plot_garage():
    title = '车库口停车占用与车头间距'
    fig, axes = plt.subplots(1, 2, figsize=(10.9, 4.4), layout='constrained')
    fig.suptitle(title, x=.05, ha='left', fontweight='bold', fontsize=18)
    tables = [read(f'seed{seed}/garage.csv') for seed in SEEDS]
    times = numeric(tables[0], 'time_s')
    time_series(axes[0], times, numeric(tables[0], 'observed'),
                np.array([numeric(table, 'simulated') for table in tables]))
    clock(axes[0], range(80, 141, 15))
    axes[0].set_title('车库连接段内停驶车辆', loc='left')
    axes[0].set_ylabel('车辆数')
    axes[0].legend(frameon=False, fontsize=8)
    with (OUT.parent / 'metrics.csv').open(encoding='utf-8') as file:
        rows = list(csv.DictReader(file))
    baseline = numeric([row for row in rows if row['variant'] == 'v20'], 'lane12_head_spacing_m')
    current = [row for row in rows if row['variant'] == 'l12']
    obs = numeric(current, 'observed_lane12_head_spacing_m')
    sim = numeric(current, 'lane12_head_spacing_m')
    values = [obs.mean(), baseline.mean(), sim.mean()]
    bars = axes[1].bar(['实测', 'SUMO 第 20 版', 'SUMO 第 21 版'], values,
                       color=[OBS, '#8291a0', SIM], width=.6)
    axes[1].bar_label(bars, fmt='%.1f', padding=3)
    axes[1].set_ylim(0, 28)
    axes[1].set_ylabel('米')
    axes[1].set_title('08:31:48.8 · 12 号道最大车头间距', loc='left')
    for ax in axes:
        ax.grid(axis='y', alpha=.24)
        ax.set_axisbelow(True)
    save(fig, '05_garage_queue.png', title)


def plot_errors(groups):
    title = '逐车驶出时刻与位置误差'
    fig, axes = figures(title, '正值表示仿真晚于实测｜位置误差按共同在场期间的同一秒配对，先对单车取均值')
    ax_exit, ax_pos, ax_left, ax_mae = axes
    rng = np.random.default_rng(42)
    for i, (side, label) in enumerate(SIDES.items()):
        rows = groups[42][side]
        err = numeric(rows, 'sim_exit_s') - numeric(rows, 'obs_exit_s')
        pos = numeric(rows, 'position_error_m')
        jitter = i + rng.uniform(-.15, .15, len(rows))
        ax_exit.scatter(jitter, err, color=SIM, s=12, alpha=.45, linewidths=0)
        ax_exit.scatter(i, np.median(err), color='#24262a', marker='D', s=22, zorder=3)
        fit = np.isfinite(pos)
        ax_pos.scatter(jitter[fit], pos[fit], color=SIM, s=12, alpha=.45, linewidths=0)
        ax_pos.scatter(i, np.median(pos[fit]), color='#24262a', marker='D', s=22, zorder=3)
        ax_pos.text(i, .96, f'n={fit.sum()}', transform=ax_pos.get_xaxis_transform(),
                    ha='center', va='top', fontsize=8)
        estimates = []
        for seed in SEEDS:
            sample = groups[seed][side]
            estimates.append(np.abs(numeric(sample, 'sim_exit_s') - numeric(sample, 'obs_exit_s')).mean())
        mean = np.mean(estimates)
        ax_mae.bar(i, mean, color=SIM, width=.55,
                   yerr=[[mean-min(estimates)], [max(estimates)-mean]], capsize=4)
    for ax in (ax_exit, ax_pos, ax_mae):
        ax.set_xticks(range(len(SIDES)), list(SIDES.values()))
        ax.set_xlim(-.55, len(SIDES)-.45)
    ax_exit.axhline(0, color='#5f6c77', lw=1)
    ax_exit.set_title('驶出时刻偏差 · 种子 42', loc='left')
    ax_exit.set_ylabel('仿真减实测（秒）')
    ax_pos.set_title('同一时刻平面位置差 · 种子 42', loc='left')
    ax_pos.set_ylabel('米')
    ax_pos.margins(y=.18)
    ax_mae.set_title('驶出时刻平均绝对误差 · 三种子', loc='left')
    ax_mae.set_ylabel('秒')
    left = [row for row in groups[42]['N'] if row['exit_side'] == 'E']
    obs, sim = (numeric(left, f'{key}_exit_s') for key in ('obs', 'sim'))
    far = np.abs(sim - obs) >= 70
    limit = np.ceil(max(obs.max(), sim.max())/60)*60
    ax_left.plot([0, limit], [0, limit], c='#697680', lw=1)
    for mask, color, label in [(~far, OBS, '绝对误差 < 70 秒'), (far, SIM, '绝对误差 ≥ 70 秒')]:
        ax_left.scatter(obs[mask], sim[mask], color=color, s=15, label=f'{label} · {mask.sum()} 辆')
    ax_left.set(xlim=(0, limit), ylim=(0, limit), xlabel='实测（秒）', ylabel='SUMO（秒）')
    ax_left.set_title('北左转驶出时刻 · 种子 42', loc='left')
    ax_left.legend(frameon=False, fontsize=8, loc='upper left')
    save(fig, '06_vehicle_errors.png', title)


def index():
    sections = ''.join(f'<section><h2>{title}</h2><a href="{name}"><img src="{name}" alt="{title}"></a></section>'
                       for name, title in FIGURES)
    (OUT / 'index.html').write_text(f'''<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>J2 第 21 版交通指标对比</title>
<style>
body {{margin:0; background:#eef2f5; color:#152b3b; font:16px/1.65 system-ui,sans-serif}}
main {{max-width:1100px; margin:auto; padding:28px}}
section {{background:white; padding:16px 22px; margin:20px 0; border-radius:10px}}
img {{width:100%; display:block}} h2 {{font-size:18px}} a {{color:#195d92}}
</style>
<main><header><h1>J2 第 21 版交通指标对比</h1>
<p>四个进口共 310 辆。SUMO 使用车库口只放开 12 号道的版本。
时间序列展示种子 42、43、44 的均值与范围。逐车分布采用与第 21 版视频一致的种子 42。</p>
<p>从输入请求到驶出的耗时包含仿真插入等待，初始车辆从 08:30:00 计时。
速度和停车时间从车辆在两份轨迹中均已出现的时刻开始，各自计算到同一出口断面，仅纳入两份轨迹都连续的车辆。
停车阈值为低于 0.5 米/秒且持续至少 1 秒。位置误差包含由放行早晚引起的位移差。</p>
<p><a href="per_vehicle.csv">逐车数据</a> · <a href="protocol_metrics.json">三种子评价结果</a></p></header>
{sections}</main></html>''', encoding='utf-8')


def main():
    font = Path('C:/Windows/Fonts/msyh.ttc')
    if font.exists():
        font_manager.fontManager.addfont(str(font))
        plt.rcParams['font.family'] = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams.update({'axes.spines.top': False, 'axes.spines.right': False,
                         'axes.unicode_minus': False, 'font.size': 10})
    all_rows = read('per_vehicle.csv')
    groups = {seed: {side: [row for row in all_rows
                            if row['seed'] == str(seed) and row['approach'] == side]
                     for side in SIDES} for seed in SEEDS}
    plot_flows(groups, cumulative=True)
    plot_flows(groups, cumulative=False)
    plot_motion(groups, read('seed42/travel_pairs.csv'))
    plot_north()
    plot_garage()
    plot_errors(groups)
    index()


if __name__ == '__main__':
    main()
