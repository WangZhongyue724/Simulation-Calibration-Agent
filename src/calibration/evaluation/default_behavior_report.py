"""Produce default-parameter comparisons from evaluation packages, without re-running SUMO."""
import argparse
import json
from pathlib import Path
from statistics import mean, stdev

import numpy as np
import pandas as pd

from src.calibration.evaluation import plot_demand_metrics, plot_signal_metrics, visualizer
from src.calibration.evaluation.plot_network_metrics import configure_fonts, plt, style

BEHAVIOR = '5_behavior_calibration'
OBS, SIM = '#246499','#ae5637'


def frame(summary_path, report, key):
    manifest = report['meta']['artifacts'] | report['stages'][BEHAVIOR]['extended_metrics']['artifacts']
    entry = manifest[key]
    parent = summary_path.parent.resolve()
    path = (parent/entry['path']).resolve()
    if not path.is_relative_to(parent) or visualizer.digest(path)!=entry['sha256']:
        raise ValueError(f'Missing, changed, or external metric artifact: {key}')
    return pd.read_csv(path)


def values(s):
    st = s['stages']; b = st[BEHAVIOR]; d = b['extended_metrics']
    cp, up, pos = (d[k] for k in ('common_checkpoint_speed','queued_startup_speed','same_lane_longitudinal_position'))
    safety = st['4_safety_and_alignment']['extended_metrics']
    input_audit = st['2_demand_and_initial_state']['extended_metrics']
    signal = st['3_signal_timing_inference']['extended_metrics']
    cross = b['cross_cycle_by_observed_lane']
    return dict(total_score=s['verdict']['total_score'], **b['objectives'],
                exit_mae_s=b['exit_mae_s'], same_checkpoint_speed_mae_mps=cp['speed_error_mps']['mae'],
                same_checkpoint_pairs=cp['paired_total'], startup_pairs=up['paired_starts'],
                startup_observed_count=up['observed_starts'], startup_offset_bias_s=up['start_offset_s']['bias'],
                startup_offset_mae_s=up['start_offset_s']['mae'],
                startup_same_clock_speed_mae_mps=up['same_clock_speed_mps']['mae'],
                startup_aligned_speed_mae_mps=up['onset_aligned_speed_mps']['mae'],
                same_lane_position_rmse_m=pos['rmse'], same_lane_position_mae_m=pos['mae'],
                same_lane_position_coverage=pos['coverage'],
                north_left_stop_sequence_inversions=b['sequence_inversions']['stop']['inversions'],
                north_left_early_cross_cycle=sum(row['early'] for row in cross.values()),
                north_left_late_cross_cycle=sum(row['late'] for row in cross.values()),
                max_insertion_delay_s=input_audit['insertion_delay_and_uninserted']['max_s'],
                completed=safety['vehicle_completion_rate']['normal_completed_count'],
                collisions=safety['collisions_and_teleports']['collisions'],
                teleports=safety['collisions_and_teleports']['teleports'],
                red_non_right_simulated=signal['red_light_entry_audit']['simulated']['non_right_red_entries'])


def choose_pairs(rows, obs, sim):
    return rows.dropna(subset=[obs,sim])


def movement_table(path, s):
    pairs = frame(path,s,'vehicle_pairs')
    rows = []
    for key, base in pairs.groupby('group'):
        g = choose_pairs(base,'obs_exit_s','sim_exit_s')
        travel = choose_pairs(base,'obs_travel_s','sim_travel_s')
        err = g.exit_error_s
        rows.append(dict(movement=key,exit_pairs=len(g),exit_time_mae_s=err.abs().mean(),exit_time_bias_s=err.mean(),
                         early_70s=int((err<=-70).sum()),late_70s=int((err>=70).sum()),
                         travel_pairs=len(travel),travel_observed_mean_s=travel.obs_travel_s.mean(),
                         travel_simulated_mean_s=travel.sim_travel_s.mean(),travel_time_mae_s=travel.travel_error_s.abs().mean()))
    return pd.DataFrame(rows)


def panels(path,s,out):
    pairs = frame(path,s,'vehicle_pairs')
    q,d = (frame(path,s,k) for k in ('queue_timeseries','discharge_timeseries'))
    cp,start,pos = (frame(path,s,k) for k in ('behavior_checkpoint_speeds','behavior_startup_speeds','behavior_longitudinal_positions'))
    configure_fonts()
    fig,axs = plt.subplots(2,3,figsize=(19,10),layout='constrained')
    fig.suptitle(f"J2 默认行为参数与实测对照 · 种子 {s['meta']['seed']}",fontsize=19,fontweight='bold')
    ax = axs[0,0]
    style(ax,'(a) 分转向平均行程时间')
    valid = choose_pairs(pairs,'obs_travel_s','sim_travel_s')
    groups = valid.groupby('group')[['obs_travel_s','sim_travel_s']].mean()
    for i,(k,c,label) in enumerate([('obs_travel_s',OBS,'实测'),('sim_travel_s',SIM,'默认仿真')]):
        ax.bar(np.arange(len(groups))+(i-.5)*.36,groups[k],.36,color=c,label=label)
    ax.set(xticks=range(len(groups)),xticklabels=groups.index,ylabel='时间 (s)')
    ax.legend(frameon=False)
    for ax,table,label,title in [(axs[0,1],q,'停车车辆数','(b) 北左转分道排队'),
                                (axs[0,2],d,'累计过线车辆数','(c) 北左转分道累计放行')]:
        style(ax,title)
        for j,(lane,g) in enumerate(table.groupby('lane')):
            for side,color,tag in [('observed',OBS,'实测'),('simulated',SIM,'仿真')]:
                ax.step(g.time_s,g[side],where='post',color=color,ls=('-','--')[j%2],lw=1.35,label=f'{lane} 道 {tag}')
        ax.set(xlabel='评价时间 (s)',ylabel=label)
        ax.legend(frameon=False,ncol=2,fontsize=8)
    ax = axs[1,0]
    style(ax,'(d) 共同断面逐车速度')
    for approach,g in cp.groupby('approach'):
        ax.scatter(g.observed_speed_mps,g.simulated_speed_mps,s=13,alpha=.7,label=approach)
    limit = max(1,cp[['observed_speed_mps','simulated_speed_mps']].max().max())
    ax.plot([0,limit],[0,limit],color='#8a9bad',ls='--')
    ax.set(xlabel='实测 (m/s)',ylabel='仿真 (m/s)')
    ax.legend(frameon=False,ncol=2)
    ax = axs[1,1]
    style(ax,'(e) 排队起步速度曲线 · 同车同周期')
    for mode,caption,ls in [('onset_aligned','各自起步对齐','-'),('same_clock','统一评价钟','--')]:
        sim_column=mode+'_simulated_mps'
        g=start.dropna(subset=['observed_mps',sim_column]).groupby('elapsed_s')[['observed_mps',sim_column]].mean()
        ax.plot(g.index,g.observed_mps,color=OBS,ls=ls,label=f'实测 · {caption}')
        ax.plot(g.index,g[sim_column],color=SIM,ls=ls,label=f'仿真 · {caption}')
    ax.set(xlabel='起步后时间 (s)',ylabel='平均速度 (m/s)')
    ax.legend(frameon=False,fontsize=7.5)
    ax = axs[1,2]
    style(ax,'(f) 同车同刻同道纵向位置')
    paired = pos.loc[pos.status.eq('paired')]
    for state,g in paired.groupby('state'):
        label={'stopped':'停车','moving':'行驶','startup':'起步'}.get(state,state)
        selected=g.iloc[::max(1,len(g)//2400)]
        ax.scatter(selected.observed_station_m,selected.simulated_station_m,s=4,alpha=.23,label=label)
    limit = max(1,paired[['observed_station_m','simulated_station_m']].max().max())
    ax.plot([0,limit],[0,limit],color='#8a9bad',ls='--')
    ax.set(xlabel='实测沿车道里程 (m)',ylabel='仿真沿车道里程 (m)')
    ax.legend(frameon=False)
    fig.savefig(out/'default_vs_observed_6panel.png',dpi=170,facecolor='white')
    plt.close(fig)


def movement_and_cycles(path,s,out,movements):
    fig,axs = plt.subplots(1,2,figsize=(13,4.7),layout='constrained')
    ordered = movements.sort_values('exit_time_mae_s')
    ax = axs[0]
    style(ax,'分转向驶出时差 · MAE 与带符号偏差','x')
    ax.barh(ordered.movement,ordered.exit_time_mae_s,color=OBS,alpha=.78,label='MAE')
    ax.scatter(ordered.exit_time_bias_s,ordered.movement,color=SIM,marker='D',s=22,label='仿真 − 实测')
    ax.axvline(0,color='#8596a7',lw=.8)
    ax.set_xlabel('时间 (s)')
    ax.legend(frameon=False)
    ax = axs[1]
    style(ax,'北左转分周期饱和车头时距')
    cycles = frame(path,s,'cycle_metrics')
    selected = cycles.loc[cycles.movement.eq('N_to_E') & cycles.lane.isin(['11','12'])]
    for j,(lane,g) in enumerate(selected.groupby('lane')):
        for color,side,tag in [(OBS,'obs','实测'),(SIM,'sim','仿真')]:
            ax.plot(g.cycle,g[f'saturation_headway_s_{side}'],color=color,
                    marker=('o','s')[j%2],ls=('-','--')[j%2],label=f'{lane} 道 {tag}')
    ax.set(xlabel='放行周期',ylabel='车头时距 (s)',xticks=sorted(selected.cycle.unique()))
    ax.legend(frameon=False,fontsize=8,ncol=2)
    fig.savefig(out/'movement_exit_and_headway.png',dpi=170,facecolor='white')
    plt.close(fig)


def render_comparison(output):
    folder = Path(output)
    paths = sorted(folder.glob('seed*/evaluation/eval_summary.json'))
    if not paths:
        raise ValueError('No completed seed evaluations')
    summaries = [json.loads(p.read_text('utf-8')) for p in paths]
    hashes = {(s['meta']['protocol_sha256'],json.dumps(s['meta']['observation_sha256'],sort_keys=True))
              for s in summaries}
    if len(hashes)!=1:
        raise ValueError('Default runs use different frozen protocols or observations')
    target = folder/'comparison'
    target.mkdir(exist_ok=False)
    metric_rows = [dict(seed=s['meta']['seed'],**values(s)) for s in summaries]
    pd.DataFrame(metric_rows).to_csv(target/'metric_values_by_seed.csv',index=False)
    summary = {}
    for name in metric_rows[0].keys()-{'seed'}:
        samples = [r[name] for r in metric_rows if r[name] is not None]
        summary[name] = dict(mean=mean(samples) if samples else None,sd=stdev(samples) if len(samples)>1 else None,
                             seed_count=len(samples))
    (target/'metric_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2,allow_nan=False)+'\n',
                                              encoding='utf-8')
    movements = [movement_table(p,s).assign(seed=s['meta']['seed']) for p,s in zip(paths,summaries)]
    pd.concat(movements,ignore_index=True).to_csv(target/'movement_metrics.csv',index=False)
    index = next((i for i,s in enumerate(summaries) if s['meta']['seed']==42),0)
    p,s = paths[index],summaries[index]
    panels(p,s,target)
    movement_and_cycles(p,s,target,movements[index])
    visualizer.metrics(p,target/'queue_discharge_and_cycles')
    plot_demand_metrics.render(p,target/'demand')
    plot_signal_metrics.render(p,target/'signal')
    files = [{'path':f.relative_to(target).as_posix(),'sha256':visualizer.digest(f)}
             for f in sorted(target.rglob('*')) if f.is_file()]
    (target/'comparison_manifest.json').write_text(json.dumps(dict(representative_seed=s['meta']['seed'],
        sources=[dict(path=str(p.resolve()),sha256=visualizer.digest(p)) for p in paths],files=files),
        ensure_ascii=False,indent=2)+'\n',encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True,help='Directory containing existing seed runs')
    args = parser.parse_args()
    render_comparison(args.output)


if __name__=='__main__':
    main()
