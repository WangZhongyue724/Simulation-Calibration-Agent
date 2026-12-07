"""Render the seven signal checks from a protocol-bound eval_summary.json.

The script never launches SUMO. It consumes the stage-3 extended metrics that
``evaluator.py`` already wrote, so the figures and the JSON remain read-only
diagnostics attached to the frozen evaluation package.
"""

import argparse
from collections import OrderedDict
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

STAGE = '3_signal_timing_inference'
ASPECT_COLORS = {'green': '#2f8f62', 'yellow': '#d8a12b', 'red': '#c65a5a',
                 'unknown': '#c8d1da'}
SIDE_STYLES = OrderedDict((
    ('observed', ('#246499', 'o', '实测')),
    ('simulated', ('#b8563b', '^', '仿真')),
))
INK, TEXT, GRID = '#20364c', '#43576b', '#e2e9f0'
REASON_LABELS = {
    'no_initial_queue': 'N/A·无排队',
    'undersaturated_early_clear': 'N/A·提前放空',
    'unmatched_cycle': 'N/A·单侧缺失',
    'empty_cycle': 'N/A·无车',
    'window_censored': 'N/A·窗口截断',
}


def digest(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def read_summary(path):
    return json.loads(Path(path).read_text('utf-8'))


def configure_fonts():
    from matplotlib import font_manager, pyplot as plt
    fallback = []
    for path in (Path('C:/Windows/Fonts/msyh.ttc'),
                 Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')):
        if path.is_file():
            font_manager.fontManager.addfont(str(path))
            fallback.append(font_manager.FontProperties(fname=str(path)).get_name())
    plt.rcParams.update({'font.family': [*fallback, 'Microsoft YaHei', 'SimHei', 'DejaVu Sans'],
                         'axes.unicode_minus': False, 'pdf.fonttype': 42,
                         'axes.labelcolor': INK, 'text.color': INK,
                         'xtick.color': TEXT, 'ytick.color': TEXT})


def style(ax, title, grid='y'):
    ax.set_title(title, loc='left', fontsize=13.5, fontweight='bold', pad=12)
    ax.set_axisbelow(True)
    ax.grid(axis=grid, color=GRID, linewidth=.75)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    for side in ('left', 'bottom'):
        ax.spines[side].set_color('#b9c7d4')
    ax.tick_params(length=3, labelsize=9.5)


def unavailable(ax, message):
    ax.text(.5, .48, message, ha='center', va='center', color=TEXT, transform=ax.transAxes)
    ax.set_xticks([])
    ax.set_yticks([])


def signal_controller(summary):
    stage = summary.get('stages', {}).get(STAGE, {})
    extended = stage.get('extended_metrics') or {}
    controllers = extended.get('controllers') or {}
    if not controllers:
        return None, None, extended
    controller_id = sorted(controllers)[0]
    return controller_id, controllers[controller_id], extended


def movement_order(rows):
    order = []
    for row in rows:
        key = row.get('movement')
        if key is not None and key not in order:
            order.append(key)
    return order


def group_positions(rows):
    """Assign consecutive x positions per movement with a visual gap between groups."""
    positions, groups, cursor = {}, OrderedDict(), 0.
    for movement in movement_order(rows):
        members = [row for row in rows if row.get('movement') == movement]
        start = cursor
        for row in members:
            positions[(movement, row.get('cycle'), row.get('start_s'))] = cursor
            cursor += 1.
        groups[movement] = (start, cursor-1.)
        cursor += .9
    return positions, groups, cursor


def mark_groups(ax, groups, labels=None):
    ax.set_xticks([(a+b)/2 for a, b in groups.values()],
                  [(labels or {}).get(k, k) for k in groups])
    for a, b in list(groups.values())[:-1]:
        ax.axvline(b+.45, color='#d5dee7', linewidth=.8, zorder=0)


def panel_timeline(ax, controller, controller_id):
    rows = controller.get('phase_timeline') or []
    simulated = controller.get('phase_timeline_simulated') or []
    horizon = controller.get('analysis_horizon_s')
    if not rows:
        unavailable(ax, '无动态相位时间轴（仅静态预检时不生成）')
        return
    movements = movement_order(rows)
    ymap = {name: i for i, name in enumerate(movements)}
    for row in rows:
        y = ymap[row['movement']]
        ax.barh(y, row['end_s']-row['start_s'], left=row['start_s'], height=.62,
                color=ASPECT_COLORS.get(row['aspect'], ASPECT_COLORS['unknown']),
                alpha=.46, linewidth=0, zorder=2)
    for row in simulated:
        y = ymap.get(row['movement'])
        if y is None:
            continue
        ax.barh(y-.40, row['end_s']-row['start_s'], left=row['start_s'], height=.09,
                color=ASPECT_COLORS.get(row['aspect'], ASPECT_COLORS['unknown']),
                alpha=.95, linewidth=0, zorder=3)
    crossings = controller.get('red_light_entry_audit', {}).get('crossings', {})
    for side, (color, _, label) in SIDE_STYLES.items():
        events = crossings.get(side) or []
        offset = -.20 if side == 'observed' else .20
        xs = [event['t_s'] for event in events if event.get('movement') in ymap]
        ys = [ymap[event['movement']]+offset for event in events if event.get('movement') in ymap]
        red = [event.get('lamp') == 'red' for event in events if event.get('movement') in ymap]
        ax.scatter(xs, ys, s=20, marker='|', color=color, linewidth=1.0,
                   alpha=.90, zorder=5, label=label)
        if any(red):
            ax.scatter([x for x, flag in zip(xs, red) if flag],
                       [y for y, flag in zip(ys, red) if flag],
                       s=34, marker='o', facecolor='none', edgecolor='#a32626',
                       linewidth=.9, zorder=6)
    ax.set_yticks(range(len(movements)), movements)
    ax.invert_yaxis()
    ax.set(xlim=(0, horizon or max(row['end_s'] for row in rows)),
           xlabel='时间（s）', ylabel='受控流向')
    from matplotlib.patches import Patch
    from matplotlib.lines import Line2D
    handles = [Patch(color=ASPECT_COLORS['green'], alpha=.55, label='绿'),
               Patch(color=ASPECT_COLORS['yellow'], alpha=.55, label='黄'),
               Patch(color=ASPECT_COLORS['red'], alpha=.55, label='红'),
               Line2D([0], [0], marker='|', color=SIDE_STYLES['observed'][0], lw=1.0,
                      markersize=8, label='实测'),
               Line2D([0], [0], marker='|', color=SIDE_STYLES['simulated'][0], lw=1.0,
                      markersize=8, label='仿真'),
               Line2D([0], [0], marker='o', color='none', markeredgecolor='#a32626',
                      markersize=7, label='红灯进入')]
    ax.legend(handles=handles, loc='upper center', bbox_to_anchor=(0.5, -0.11),
              ncols=6, frameon=False, fontsize=8.3)
    style(ax, f'（a）相位时间轴与过线时刻 · {controller_id}', grid='x')


def panel_sync(ax, controller):
    sync = controller.get('phase_onset_sync_offset') or {}
    cycles = sync.get('cycles') or []
    if not cycles:
        unavailable(ax, '无逐周期同步偏移（动态输入缺失）')
        return
    positions, groups, end = group_positions(cycles)
    threshold = abs(float(controller.get('_threshold', 1.0)))
    ax.axhspan(-threshold, threshold, color='#eaf3ea', zorder=0)
    ax.axhline(0, color='#708197', lw=.9)
    for value in (-threshold, threshold):
        ax.axhline(value, color='#4b8a5d', lw=1.0, ls='--')
    onset = [row for row in cycles if row.get('onset_offset_s') is not None]
    tail = [row for row in cycles if row.get('end_offset_s') is not None]
    if onset:
        ax.scatter([positions[(r['movement'], r.get('cycle'), r.get('start_s'))] for r in onset],
                   [r['onset_offset_s'] for r in onset], s=34, marker='o',
                   facecolor='#246499', edgecolor='white', linewidth=.4,
                   zorder=4, label='首车过线偏移')
    if tail:
        ax.scatter([positions[(r['movement'], r.get('cycle'), r.get('start_s'))] for r in tail],
                   [r['end_offset_s'] for r in tail], s=36, marker='s',
                   facecolor='#b8563b', edgecolor='white', linewidth=.4,
                   zorder=4, label='末车过线偏移')
    lows = [r['onset_offset_s'] for r in onset] + [r['end_offset_s'] for r in tail]
    values = [abs(v) for v in lows]
    top = max([2.0, *(values or [0])]) + .35
    bottom = min(-1.6, min(lows or [-1.6])-1.0)
    for row in cycles:
        x = positions[(row['movement'], row.get('cycle'), row.get('start_s'))]
        for event, dx in (('onset', -.12), ('end', .12)):
            if row.get(event+'_offset_s') is not None:
                continue
            label = REASON_LABELS.get(row.get(event+'_reason'), 'N/A')
            ax.text(x+dx, .02 if event == 'onset' else .97, label,
                    transform=ax.get_xaxis_transform(), rotation=90, ha='center',
                    va='bottom' if event == 'onset' else 'top', fontsize=5.7,
                    color='#9aa8b7', clip_on=True)
    ax.set_ylim(bottom, top)
    mark_groups(ax, groups)
    ax.set_xticklabels([label for label in groups], rotation=28, ha='right', fontsize=8)
    onset_summary = sync.get('onset', {})
    end_summary = sync.get('end', {})
    def paired_summary(label, item):
        count = f"{item.get('eligible_cycles', 0)}/{item.get('total_cycles', len(cycles))}"
        bias, mae = item.get('bias_s'), item.get('mae_s')
        error = 'N/A' if bias is None or mae is None else f'{bias:+.2f}/{mae:.2f} s'
        return f'{label} {count} · Bias/MAE {error}'
    ax.set(ylabel='仿真 − 实测（s）',
           xlabel='周期窗口（按受控流向分组）\n' +
                  '    '.join([paired_summary('首车', onset_summary),
                              paired_summary('末车', end_summary)]))
    ax.legend(loc='upper right', frameon=False, fontsize=8.5)
    style(ax, f"（b）分周期首车／末车同步偏移 · 未配对 {sync.get('unmatched_cycle_count_any', 0)}", grid='y')


def panel_audit(ax, controller):
    red = controller.get('red_light_entry_audit') or {}
    clear = controller.get('yellow_and_all_red_clearance_alignment') or {}
    if not red or not clear:
        unavailable(ax, '无闯红灯／清空审计（动态输入缺失）')
        return
    categories = [
        ('非右转\n红灯进入', lambda side: red.get(side, {}).get('non_right_red_entries')),
        ('规则允许\n红灯右转', lambda side: red.get(side, {}).get('permitted_rtor_entries')),
        ('未有规则支持\n红灯右转', lambda side: red.get(side, {}).get('unauthorized_right_red_entries')),
        ('黄灯\n过线', lambda side: clear.get(side, {}).get('yellow_crossings')),
        ('全红结束\n残留车次', lambda side: clear.get(side, {}).get('all_red_residual_vehicles')),
    ]
    xs = np.arange(len(categories))
    width = .36
    for offset, (side, (color, _, label)) in zip((-.18, .18), SIDE_STYLES.items()):
        values = [draw(side) for _, draw in categories]
        for x, value in zip(xs+offset, values):
            if value is None:
                ax.text(x, .15, 'N/A', ha='center', va='bottom', fontsize=8.5, color=TEXT)
            else:
                ax.bar(x, value, width, color=color, alpha=.88)
                ax.annotate(f'{value:g}', (x, value), xytext=(0, 3), textcoords='offset points',
                            ha='center', fontsize=8.5, color=color)
    ax.set_xticks(xs, [name for name, _ in categories])
    ax.set(ylabel='车辆数或车次', xlabel='红灯进入、黄灯通过与全红清空')
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=color, label=label) for color, _, label in SIDE_STYLES.values()],
              frameon=False, fontsize=8.5, loc='upper right')
    style(ax, '（c）闯红灯与黄灯／全红清空审计')


def panel_coverage(ax, controller, threshold):
    window = controller.get('cycle_green_discharge_window_match') or {}
    rows = window.get('cycles') or []
    if not rows:
        unavailable(ax, '无逐周期放行窗口覆盖率（动态输入缺失）')
        return
    positions, groups, _ = group_positions(rows)
    ax.axhspan(0, threshold*100, color='#fbeeee', zorder=0)
    ax.axhline(threshold*100, color='#a24949', lw=1.1, ls='--', label=f'{threshold:.0%} 阈值')
    anomalies = {(r['movement'], r.get('cycle')): set(r.get('sides', []))
                 for r in window.get('anomalous_cycles', [])}
    for side, (color, marker, label) in SIDE_STYLES.items():
        values = [(row, row.get(side, {}).get('coverage_rate')) for row in rows]
        xs = [positions[(row['movement'], row.get('cycle'), row.get('start_s'))]
              for row, value in values if value is not None]
        ys = [value*100 for row, value in values if value is not None]
        ax.scatter(xs, ys, s=28, marker=marker, facecolor=color, edgecolor='white',
                   linewidth=.35, zorder=4, label=label)
        bad = [(positions[(row['movement'], row.get('cycle'), row.get('start_s'))], value*100)
               for row, value in values if value is not None and value < threshold]
        if bad:
            ax.scatter([x for x, _ in bad], [v for _, v in bad], s=78, marker='o',
                       facecolor='none', edgecolor='#a32626', linewidth=1.1, zorder=5)
    for row in rows:
        x = positions[(row['movement'], row.get('cycle'), row.get('start_s'))]
        if row.get('observed', {}).get('coverage_rate') is None and row.get('simulated', {}).get('coverage_rate') is None:
            ax.text(x, 1.5, 'N/A·无车', rotation=90, ha='center', va='bottom',
                    fontsize=6.2, color='#9aa8b7')
    mark_groups(ax, groups)
    ax.set_xticklabels(list(groups), rotation=28, ha='right', fontsize=8)
    ax.set_ylim(0, 106)
    ax.set(ylabel='覆盖率（%）', xlabel='周期窗口（按受控流向分组）')
    observed = window.get('observed', {})
    simulated = window.get('simulated', {})
    def percent(side):
        rate = side.get('coverage_rate')
        return f'{rate:.1%}' if rate is not None else 'N/A'
    ax.legend(loc='lower right', frameon=False, fontsize=8.5, ncols=3)
    style(ax, f"（d）分周期绿＋黄有效放行窗口覆盖率 · 实测 {percent(observed)}"
              f" · 仿真 {percent(simulated)} · 异常 {len(anomalies)} 个周期窗口")


def render(summary_path, output, force=False):
    summary = read_summary(summary_path)
    controller_id, controller, extended = signal_controller(summary)
    if controller is None:
        raise ValueError(f'{summary_path} has no stage-3 signal extended_metrics')
    threshold = float(extended.get('thresholds', {}).get('discharge_window_coverage_threshold', .95))
    sync_threshold = float(extended.get('thresholds', {}).get('onset_sync_bias_threshold_s', 1.0))
    controller = {**controller, '_threshold': sync_threshold}

    from matplotlib import pyplot as plt
    configure_fonts()
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    seed = summary.get('meta', {}).get('seed')

    def save(fig, name):
        path = output/name
        if path.exists() and not force:
            raise FileExistsError(f'{path} already exists; pass --force to replace')
        fig.savefig(path, dpi=250, facecolor='white')
        plt.close(fig)
        return path

    panels = (
        ('01_signal_phase_timeline.png', lambda ax: panel_timeline(ax, controller, controller_id)),
        ('02_signal_cycle_sync_offset.png', lambda ax: panel_sync(ax, controller)),
        ('03_signal_entry_clearance_audit.png', lambda ax: panel_audit(ax, controller)),
        ('04_signal_discharge_coverage.png', lambda ax: panel_coverage(ax, controller, threshold)),
    )
    files = []
    for name, draw in panels:
        fig, ax = plt.subplots(figsize=(14.5, 8.2) if 'timeline' in name else (13.5, 7.2),
                               layout='constrained')
        draw(ax)
        files.append(save(fig, name))

    fig, axes = plt.subplots(2, 2, figsize=(20, 14), layout='constrained')
    fig.suptitle(f'信号配时 7 项指标诊断  ·  控制器 {controller_id}  ·  种子 {seed}',
                 fontsize=20, fontweight='bold')
    for label, ax, (_, draw) in zip('abcd', axes.flat, panels):
        draw(ax)
    files.append(save(fig, 'j2_signal_timing_4panel.png'))

    result = dict(
        meta=dict(summary=str(Path(summary_path).resolve()), summary_sha256=digest(summary_path),
                  protocol_sha256=summary.get('meta', {}).get('protocol_sha256'),
                  seed=seed, run=summary.get('meta', {}).get('run')),
        stage=STAGE, controller_id=controller_id,
        thresholds=extended.get('thresholds'), reference=extended.get('reference'),
        static_only=extended.get('static_only'),
        metrics={key: value for key, value in controller.items() if not key.startswith('_')},
        files=[dict(path=path.name, sha256=digest(path)) for path in files],
    )
    payload = output/'signal_timing_metrics.json'
    payload.write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    files.append(payload)
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--summary', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--force', action='store_true', help='Replace existing files in --output')
    args = parser.parse_args()
    files = render(args.summary, args.output, force=args.force)
    print(json.dumps({'files': [str(path) for path in files]}, ensure_ascii=False))


if __name__ == '__main__':
    main()
