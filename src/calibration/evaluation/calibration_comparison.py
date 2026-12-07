"""Build before/after charts and matched-sample calibration results from frozen outputs."""
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from src.calibration.evaluation import verifier
from src.calibration.evaluation.default_behavior_report import frame, values, movement_table
from src.calibration.evaluation.plot_network_metrics import configure_fonts, plt, style
from src.calibration.evaluation.visualizer import digest

COLORS = ('#246499','#b15d43','#168269')
LABELS = ('实测','标定前','标定后')


def join_tables(a,b,keys,columns):
    return a[keys+columns].merge(b[keys+columns],on=keys,validate='one_to_one',suffixes=('_before','_after'))


def comparable_samples(tables,seed):
    (cp0,cp1),(st0,st1),(po0,po1) = (tables[key] for key in ('behavior_checkpoint_speeds','behavior_startup_speeds',
                                                             'behavior_longitudinal_positions'))
    checkpoints = join_tables(cp0,cp1,['trajectory','approach'],['observed_speed_mps','simulated_speed_mps','speed_error_mps'])
    startup = join_tables(st0,st1,['trajectory','movement','controller','cycle','elapsed_s'],
        ['observed_mps','onset_aligned_simulated_mps','same_clock_simulated_mps',
         'onset_aligned_error_mps','same_clock_error_mps'])
    positions = join_tables(po0[po0.status.eq('paired')],po1[po1.status.eq('paired')],
                            ['trajectory','t','observed_lane','state'],['longitudinal_error_m'])
    results = []
    def add(metric,group,table,key,rmse=False):
        paired=table[[key+'_before',key+'_after']].dropna()
        a,b=(paired[key+'_'+side].to_numpy() for side in ('before','after'))
        def reduce(v):
            return (np.sqrt(np.mean(v**2)) if rmse else abs(v).mean()) if len(v) else None
        results.append(dict(seed=seed,metric=metric,group=group,n=len(paired),before=reduce(a),after=reduce(b)))
    for name,key,t in [('checkpoint_speed_mae','speed_error_mps',checkpoints),
                       ('startup_onset_aligned_speed_mae','onset_aligned_error_mps',startup),
                       ('startup_same_clock_speed_mae','same_clock_error_mps',startup),
                       ('longitudinal_position_rmse','longitudinal_error_m',positions)]:
        add(name,'all',t,key,rmse=t is positions)
    for approach,g in checkpoints.groupby('approach'):
        add('checkpoint_speed_mae',approach,g,'speed_error_mps')
    for state,g in positions.groupby('state'):
        add('longitudinal_position_rmse',state,g,'longitudinal_error_m',rmse=True)
    return checkpoints,startup,positions,results


def charts(tables,cp,start,pos,out,seed):
    configure_fonts()
    fig,axs=plt.subplots(2,3,figsize=(19,10),layout='constrained')
    fig.suptitle(f'J2 实测与标定前后 · 种子 {seed}',fontsize=18,fontweight='bold')
    pre,post=tables['vehicle_pairs']
    columns=['obs_travel_s','sim_travel_s']
    travel=join_tables(pre,post,['trajectory','group'],columns).dropna()
    summary=travel.groupby('group')[['obs_travel_s_before','sim_travel_s_before','sim_travel_s_after']].mean()
    ax=axs[0,0]
    style(ax,'(a) 同车配对的分转向平均行程时间')
    for j,(name,color,label) in enumerate(zip(summary.columns,COLORS,LABELS)):
        ax.bar(np.arange(len(summary))+(j-1)*.24,summary[name],.24,color=color,label=label)
    ax.set(xticks=range(len(summary)),xticklabels=summary.index,ylabel='时间 (s)')
    ax.legend(frameon=False)
    for ax,key,title,unit in [(axs[0,1],'queue_timeseries','(b) 北左转分道排队','停车车辆数'),
                             (axs[0,2],'discharge_timeseries','(c) 北左转分道累计放行','累计过线车辆数')]:
        style(ax,title)
        a,b=tables[key]
        combined=join_tables(a,b,['time_s','lane'],['observed','simulated'])
        for k,(lane,g) in enumerate(combined.groupby('lane')):
            for field,color,label in zip(('observed_before','simulated_before','simulated_after'),COLORS,LABELS):
                ax.step(g.time_s,g[field],where='post',color=color,ls=('-','--')[k%2],lw=1.2,label=f'{lane}道 {label}')
        ax.set(xlabel='时间 (s)',ylabel=unit)
        ax.legend(frameon=False,ncol=2,fontsize=7.5)
    ax=axs[1,0]
    style(ax,'(d) 共同断面平均速度')
    cv=cp.groupby('approach')[['observed_speed_mps_before','simulated_speed_mps_before','simulated_speed_mps_after']].mean()
    for j,(name,color,label) in enumerate(zip(cv.columns,COLORS,LABELS)):
        ax.bar(np.arange(len(cv))+(j-1)*.24,cv[name],.24,color=color,label=label)
    ax.set(xticks=range(len(cv)),xticklabels=cv.index,ylabel='速度 (m/s)')
    ax.legend(frameon=False)
    ax=axs[1,1]
    style(ax,'(e) 同一批车辆的起步速度')
    for key,name,ls in [('onset_aligned','各自起步对齐','-'),('same_clock','同时钟','--')]:
        cols=['observed_mps_before',key+'_simulated_mps_before',key+'_simulated_mps_after']
        profiles=start.dropna(subset=cols).groupby('elapsed_s')[cols].mean()
        for col,color,tag in zip(cols,COLORS,LABELS):
            ax.plot(profiles.index,profiles[col],color=color,ls=ls,label=tag+' · '+name)
    ax.set(xlabel='起步段时间 (s)',ylabel='速度 (m/s)')
    ax.legend(frameon=False,ncol=2,fontsize=7.5)
    ax=axs[1,2]
    style(ax,'(f) 共同同车同刻同道样本的纵向位置')
    labels={'moving':'行驶','startup':'起步','stopped':'停车'}
    grouped=pos.groupby('state')
    states=list(grouped.groups)
    for j,side in enumerate(('before','after')):
        errors=[np.sqrt(np.mean(g['longitudinal_error_m_'+side]**2)) for _,g in grouped]
        ax.bar(np.arange(len(states))+(j-.5)*.34,errors,.34,color=COLORS[j+1],label=LABELS[j+1])
    ax.set(xticks=range(len(states)),xticklabels=[labels.get(k,k) for k in states],ylabel='RMSE (m)')
    ax.legend(frameon=False)
    fig.savefig(out/'observed_before_after_6panel.png',dpi=170)
    plt.close(fig)


def cycles_and_exit(tables,out):
    fig,axs=plt.subplots(1,2,figsize=(15,5.7),layout='constrained')
    pre,post=tables['vehicle_pairs']
    keys=['trajectory','group']
    ev=join_tables(pre,post,keys,['obs_exit_s','sim_exit_s','exit_error_s']).dropna()
    g=ev.groupby('group')[['exit_error_s_before','exit_error_s_after']].agg(lambda x:x.abs().mean())
    g=g.sort_values('exit_error_s_before')
    ax=axs[0]
    style(ax,'分转向驶出时刻 MAE','x')
    for j,col in enumerate(g.columns):
        ax.barh(np.arange(len(g))+(j-.5)*.37,g[col],.37,color=COLORS[j+1],label=LABELS[j+1])
    ax.set(yticks=range(len(g)),yticklabels=g.index,xlabel='MAE (s)')
    ax.legend(frameon=False)
    ax=axs[1]
    style(ax,'北左转分道分周期放行量')
    a,b=tables['cycle_metrics']
    data=join_tables(a,b,['movement','lane','cycle'],['count_obs','count_sim','saturation_headway_s_obs','saturation_headway_s_sim'])
    data=data.loc[data.movement.eq('N_to_E')&data.lane.isin(['11','12'])].sort_values(['lane','cycle'])
    for j,(col,label,color) in enumerate(zip(('count_obs_before','count_sim_before','count_sim_after'),LABELS,COLORS)):
        ax.bar(np.arange(len(data))+(j-1)*.25,data[col],.25,color=color,label=label)
    ax.set(xticks=range(len(data)),xticklabels=[f'{l}道\n第{c}轮' for l,c in zip(data.lane,data.cycle)],
           ylabel='过线车辆数')
    ax.legend(frameon=False,ncol=3)
    fig.savefig(out/'movement_exit_and_cycle_comparison.png',dpi=170)
    plt.close(fig)
    data.to_csv(out/'north_left_cycle_comparison.csv',index=False)


def compare(before,after,output):
    output.mkdir(parents=True,exist_ok=False)
    paths={name:{int(p.parents[1].name[4:]):p for p in root.glob('seed*/evaluation/eval_summary.json')}
           for name,root in [('before',before),('after',after)]}
    left,right=( [verifier.read(p) for p in paths[name].values()] for name in ('before','after'))
    paired=verifier.verify(left,right)
    verifier.record(paired,output/'paired_verdict.json')
    l,r,_=verifier.matched(left,right)
    table,common,movements=[],[],[]
    for seed in sorted(l):
        dirs=[paths[name][seed] for name in ('before','after')]
        for label,p,ref in zip(('before','after'),dirs,(l[seed],r[seed])):
            table.append(dict(seed=seed,phase=label,**values(ref)))
            movements.append(movement_table(p,ref).assign(seed=seed,phase=label))
        metrics=('vehicle_pairs','queue_timeseries','discharge_timeseries','cycle_metrics',
                 'behavior_checkpoint_speeds','behavior_startup_speeds','behavior_longitudinal_positions')
        tables={key:[frame(p,s,key) for p,s in zip(dirs,(l[seed],r[seed]))] for key in metrics}
        cp,start,pos,samples=comparable_samples(tables,seed)
        common.extend(samples)
        if seed==min(l):
            charts(tables,cp,start,pos,output,seed)
            cycles_and_exit(tables,output)
    pd.DataFrame(table).to_csv(output/'before_after_by_seed.csv',index=False)
    pd.DataFrame(common).to_csv(output/'matched_sample_metrics.csv',index=False)
    pd.concat(movements).to_csv(output/'before_after_by_movement.csv',index=False)
    manifest=dict(inputs={side:[dict(path=str(p),sha256=digest(p)) for p in items.values()] for side,items in paths.items()},
                  files=[dict(path=p.name,sha256=digest(p)) for p in output.iterdir()])
    (output/'comparison_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('before','after','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    options=parser.parse_args()
    compare(options.before,options.after,options.output)
