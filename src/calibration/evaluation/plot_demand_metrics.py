"""Plot read-only demand and legality diagnostics from a six-stage summary."""

import argparse
import json
from pathlib import Path

import numpy as np

from src.calibration.evaluation.evaluate import sha
from src.calibration.evaluation.plot_network_metrics import configure_fonts, plt, style, unavailable

STAGE2 = '2_demand_and_initial_state'
STAGE4 = '4_safety_and_alignment'
OBS, SIM = '#246499','#ae5637'
SIDES = ('observed','simulated')


def arrivals(ax, measured):
    style(ax,'(a) 入口断面完整跨越量 · 分进口及转向')
    report = measured['approach_turn_arrival_counts']
    rows = report['by_approach'] + report['by_movement']
    if not rows or rows[0]['simulated'] is None:
        return unavailable(ax,'缺少双侧断面过线统计')
    x = np.arange(len(rows))
    for offset, side, name, color in [(-.19,'observed','实测',OBS),(.19,'simulated','仿真',SIM)]:
        values = [row[side] for row in rows]
        ax.bar(x+offset,values,.36,label=name,color=color,alpha=.91)
    for i,row in enumerate(rows):
        ax.text(i,max(row['observed'],row['simulated'])+.6,
                f"{row['simulated']-row['observed']:+d}",ha='center',fontsize=7.5)
    divider = len(report['by_approach'])-.5
    ax.axvline(divider,color='#a8b5c2',ls='--',lw=.8)
    ax.set_xticks(x,[f"{r['approach']} → {r['exit_side']}" if r['exit_side'] else
                     f"{r['approach']} 总计" for r in rows],rotation=37,ha='right',fontsize=8)
    ax.set_ylabel('车辆数')
    ax.set_xlabel('柱顶标注仿真减实测。分箱及可见入场数见明细 JSON')
    ax.margins(y=.14)
    ax.legend(frameon=False)


def window(ax, measured):
    style(ax,'(b) 输入窗内车辆构成与完整跨越覆盖率')
    report = measured['entry_section_full_crossing_coverage']
    if any(s not in report for s in SIDES):
        return unavailable(ax,'缺少双侧窗口轨迹')
    totals = [sum(v['by_category'].values())-v['by_category']['not_seen_in_window']
              for v in (report[s] for s in SIDES)]
    groups = [
        ('initial_at_window_start','窗初在场','#92a9bf'),
        ('full_entry_crossing','完整跨线','#367a9f'),
        ('first_seen_after_entry','入口线下游首帧','#dbac56'),
        ('first_seen_after_stopline','停车线下游首帧','#a56356'),
        ('unresolved_visible_entry','入口证据不足','#c5cbd2'),
    ]
    bottom = np.zeros(2)
    for key,label,color in groups:
        counts = np.array([report[s]['by_category'][key] for s in SIDES])
        shares = counts*100/np.maximum(totals,1)
        ax.bar([0,1],shares,bottom=bottom,width=.48,color=color,label=label)
        for i, value in enumerate(counts):
            if shares[i] >= 4:
                ax.text(i,bottom[i]+shares[i]/2,f'{value}',ha='center',va='center',color='white',fontsize=9)
        bottom += shares
    labels = []
    for side,name,total in zip(SIDES,('实测','仿真'),totals):
        rate = report[side]['coverage_rate']
        label = 'N/A' if rate is None else f'{rate:.1%}'
        labels.append(f'{name} {total} 辆\n新出现车辆完整跨越率 {label}')
    ax.set_xticks([0,1],labels)
    ax.set_ylim(0,109)
    ax.set_ylabel('占窗内可见车辆比例 (%)')
    common = measured.get('common_checkpoint_crossings',{})
    if common.get('paired_total') is not None:
        counts = ' · '.join(f"{r['approach']} {r['paired']}/{r['expected']}" for r in common['by_approach'])
        ax.text(.5,.97,'可比下游断面同车配对  '+counts,transform=ax.transAxes,ha='center',
                va='top',fontsize=8,color='#2d526e')
    ax.legend(frameon=False,loc='upper center',bbox_to_anchor=(.5,-.16),ncol=3,fontsize=8)


def insertions(ax, measured):
    style(ax,'(c) 插入延误及未插入车辆')
    data = measured['insertion_delay_and_uninserted']
    values = [r['delay_s'] for r in data.get('details',[]) if r['delay_s'] is not None and
              r['time_basis'] != 'first_fcd_sample_proxy']
    if not values:
        return unavailable(ax,'缺少入场时间审计')
    threshold = measured['thresholds']['max_insertion_delay_p95_s']
    upper = max(data['max_s'],threshold,0.1)
    bins = np.linspace(0,upper*1.03, min(48,max(12,int(upper*10)+2)))
    ax.hist(values,bins=bins,color=OBS,alpha=.78,edgecolor='white',log=True)
    ax.axvline(data['p95_s'],color='#23775d',lw=1.8,label=f"P95 {data['p95_s']:.2f} s")
    ax.axvline(threshold,color='#b96556',linestyle='--',lw=1.5,label=f'警戒值 {threshold:g} s')
    ax.axvline(data['max_s'],color='#735591',linestyle=':',lw=1.6,label=f"最大 {data['max_s']:.2f} s")
    ax.text(.98,.95,f"未插入 {data['uninserted_count']} 辆  |  超警戒值 {len(data['over_threshold'])} 辆",
            transform=ax.transAxes,ha='right',va='top',fontsize=9)
    ax.set(xlabel='实际插入相对请求时刻的延误 (s)',ylabel='车辆数（对数轴）')
    ax.legend(frameon=False,loc='upper right',bbox_to_anchor=(1,.88),fontsize=8)


def legality(ax, demand, validity):
    style(ax,'(d) 初始化、车辆组成与运行合法性')
    data = {r['metric']:r for r in demand['gates']+validity['gates']}
    groups = [('initial_overlaps','初始车身重叠','count'),('initial_lane_match_rate','初始车道匹配','pct'),
              ('length_bias_abs_m','车长偏差绝对值','m'),('entry_speed_mae_mps','入场初速 MAE','m/s'),
              ('completion_rate','正常完成率','pct'),('expected_exit_match_rate','预期出口命中率','pct'),
              ('collisions','碰撞','count'),('teleports','异常传送','count')]
    def format_value(value, unit):
        return 'N/A' if value is None else f'{value:.1%}' if unit == 'pct' else (
            f'{value:g}' if unit == 'count' else f'{value:.3f} {unit}')
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_xlim(0,1)
    ax.set_ylim(0,10)
    for x,label in [(0.035,'门禁指标'),(.43,'结果'),(.61,'阈值'),(.83,'状态')]:
        ax.text(x,9.45,label,fontsize=9,fontweight='bold')
    for i,(key, label, unit) in enumerate(groups):
        y = 8.65-i*.9
        r = data[key]
        status = r['status']
        if i % 2 == 0:
            ax.axhspan(y-.33,y+.43,color='#f0f4f8',lw=0)
        ax.text(.035,y,label,fontsize=9,va='center')
        ax.text(.43,y,format_value(r['value'],unit),fontsize=9,va='center')
        ax.text(.61,y,r['operator']+' '+format_value(r['bound'],unit),fontsize=8,va='center')
        ax.text(.83,y,status,color={'PASS':'#197354','FAIL':'#a9493d','UNVERIFIED':'#687789'}.get(status,'#687789'),
                fontsize=8,fontweight='bold',va='center')
    comp = demand['vehicle_composition_and_entry_speed']
    names = sorted(comp['observed']['class_shares'].keys() | comp['simulated']['class_shares'].keys())
    if names:
        def composition(side):
            shares = comp[side]['class_shares']
            return ' / '.join(f'{k} {shares.get(k,0.):.1%}' for k in names)
        ax.text(.035,1.19,'车型构成 · 实测 '+composition('observed'),fontsize=8)
        ax.text(.035,.71,'车型构成 · 仿真 '+composition('simulated'),fontsize=8)
    ax.text(.035,.18,'状态按扩展阈值单独判定。默认 v1 门禁仍由冻结协议决定。',fontsize=8)


def render(summary_path, output, label=None):
    summary_path,output = map(Path,(summary_path,output))
    summary = json.loads(summary_path.read_text('utf-8'))
    demand = summary['stages'][STAGE2]['extended_metrics']
    legality_data = summary['stages'][STAGE4]['extended_metrics']
    output.mkdir(parents=True,exist_ok=True)
    configure_fonts()
    specs = [
        ('01_approach_turn_arrival_counts.png',lambda ax:arrivals(ax,demand)),
        ('02_window_and_crossing_coverage.png',lambda ax:window(ax,demand)),
        ('03_insertion_delay_and_uninserted.png',lambda ax:insertions(ax,demand)),
        ('04_initial_and_validity_gates.png',lambda ax:legality(ax,demand,legality_data)),
    ]
    files = []
    def save(fig,name):
        path = output/name
        fig.savefig(path,dpi=185,facecolor='white')
        plt.close(fig)
        files.append(path)
    for name,draw in specs:
        fig,ax = plt.subplots(figsize=(13,6.1),layout='constrained')
        draw(ax)
        save(fig,name)
    fig,axes = plt.subplots(2,2,figsize=(19,12.5),layout='constrained')
    title = f"交通输入与运行合法性诊断 · 种子 {summary['meta']['seed']}"
    fig.suptitle(f'{title} · {label}' if label else title,fontsize=18,fontweight='bold')
    for ax,(_,draw) in zip(axes.flat,specs):
        draw(ax)
    save(fig,'j2_demand_and_validity_4panel.png')
    path = output/'demand_and_validity_metrics.json'
    path.write_text(json.dumps(dict(meta=dict(source_summary=str(summary_path.resolve()),sha256=sha(summary_path),
        protocol_sha256=summary['meta']['protocol_sha256'],seed=summary['meta']['seed'],run=summary['meta'].get('run')),
        transport_input_consistency=demand, run_validity=legality_data,
        files=[dict(path=p.name,sha256=sha(p)) for p in files]),ensure_ascii=False,indent=2,allow_nan=False)+'\n',
        encoding='utf-8')
    return [*files,path]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--summary',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--label')
    args = parser.parse_args()
    for path in render(args.summary,args.output,args.label):
        print(path)


if __name__ == '__main__':
    main()
