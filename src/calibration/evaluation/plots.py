"""Matplotlib figures and a local HTML report for every evaluation."""
from pathlib import Path
import html,json,os,sys
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np
import pandas as pd

FONT=Path('C:/Windows/Fonts/msyh.ttc')
if FONT.exists():
    font_manager.fontManager.addfont(str(FONT))
    plt.rcParams['font.family']=font_manager.FontProperties(fname=str(FONT)).get_name()
plt.rcParams.update({'axes.unicode_minus':False,'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
OBS='#263f59';SIM='#d06d19';SIDES={'N':'直行','W':'左转','E':'右转'}


def save(fig,folder,name):
    label=(folder.parent.parent.name if folder.parent.name=='evaluation' else folder.parent.name) if folder.name=='figures' else '迭代历史'
    fig.text(.01,.008,'南进口101辆条件子集；信号候选未完全核验 | '+label,fontsize=8,color='#6b4f35')
    fig.tight_layout(rect=(0,.035,1,1))
    fig.savefig(folder/(name+'.png'),dpi=150)
    fig.savefig(folder/(name+'.svg'))
    plt.close(fig)


def clock(ax):
    ticks=np.arange(0,421,60)
    ax.set_xticks(ticks,[f'08:{30+int(x)//60:02d}' for x in ticks],rotation=25)
    ax.set_xlabel('洛杉矶当地时间 PDT')
    ax.grid(alpha=.2)


def render_report(out,pair,counts,curves,speed,result):
    out=Path(out);figures=out/'figures';figures.mkdir(exist_ok=True)
    good=pair[(pair.status_obs=='ok')&(pair.status_sim=='ok')]
    entry=good[good.kind=='entry'];initial=good[good.kind=='initial']
    fig,axes=plt.subplots(1,2,figsize=(12,4.5))
    colors={'N':'#1675a9','W':'#8b55b4','E':'#32876a'}
    for side,label in SIDES.items():
        g=entry[entry.exit_side==side]
        axes[0].scatter(g.travel_time_s_obs,g.travel_time_s_sim,s=22,label=f'{label} n={len(g)}',color=colors[side],alpha=.75)
        for col,color,kind in [('travel_time_s_obs',OBS,'实测'),('travel_time_s_sim',SIM,'仿真')]:
            a=np.sort(g[col].dropna().to_numpy())
            if len(a):axes[1].step(a,np.arange(1,len(a)+1)/len(a),where='post',color=colors[side],linestyle='-' if kind=='实测' else '--',label=f'{label} {kind}')
    vmax=max([1.,*entry.travel_time_s_obs.dropna(),*entry.travel_time_s_sim.dropna()])
    axes[0].plot([0,vmax],[0,vmax],'--',color='#777777',linewidth=1)
    axes[0].set(xlabel='实测区间旅行时间 (s)',ylabel='仿真区间旅行时间 (s)',title='逐车旅行时间：96辆后续输入车辆')
    axes[1].set(xlabel='区间旅行时间 (s)',ylabel='经验累计概率',title='旅行时间分布（左转小样本仅作描述）')
    for ax in axes:ax.legend(fontsize=8);ax.grid(alpha=.2)
    save(fig,figures,'01_travel_time')
    fig,ax=plt.subplots(figsize=(9,4))
    x=np.arange(len(initial));ax.bar(x-.18,initial.travel_time_s_obs,.36,color=OBS,label='实测')
    ax.bar(x+.18,initial.travel_time_s_sim,.36,color=SIM,label='仿真')
    ax.set_xticks(x,initial.trajectory);ax.set(ylabel='第0秒到出口的剩余时间 (s)',title='5辆初始车辆：单列评价，不混作完整旅行时间');ax.legend();ax.grid(axis='y',alpha=.2)
    save(fig,figures,'02_initial_remaining_time')
    fig,axes=plt.subplots(3,1,figsize=(11,9))
    for ax,(side,label) in zip(axes,SIDES.items()):
        g=counts[counts.exit_side==side];edges=np.r_[g.start_s,g.end_s.iloc[-1]]
        ax.stairs(g.observed,edges,color=OBS,linewidth=2,label='实测')
        ax.stairs(g.simulated,edges,color=SIM,linewidth=1.5,label='仿真')
        ax.set(ylabel='辆 / 30秒',title=label+'：出口跨线事件数');clock(ax);ax.legend(loc='upper right')
    save(fig,figures,'03_exit_counts_30s')
    fig,axes=plt.subplots(3,1,figsize=(11,9))
    for ax,(side,label) in zip(axes,SIDES.items()):
        g=curves[curves.exit_side==side]
        ax.step(g.time_s,g.observed,where='post',color=OBS,label='实测')
        ax.step(g.time_s,g.simulated,where='post',color=SIM,label='仿真')
        ax.set(ylabel='累计驶出车辆数 (辆)',title=label+'：累计驶出过程');clock(ax);ax.legend(loc='upper left')
    save(fig,figures,'04_cumulative_exits')
    fig,axes=plt.subplots(1,2,figsize=(12,4.5))
    for ax,col,title,unit in [(axes[0],'stopped_time_s','停车时间','s'),(axes[1],'stop_count','停车次数','次')]:
        for kind,marker,label in [('entry','o','后续车辆'),('initial','x','初始车辆')]:
            g=good[good.kind==kind]
            ax.scatter(g[col+'_obs'],g[col+'_sim'],s=24,marker=marker,label=label,alpha=.7)
        limit=max([1.,*good[col+'_obs'].dropna(),*good[col+'_sim'].dropna()])
        ax.plot([0,limit],[0,limit],'--',color='#777777');ax.set(xlabel=f'实测 ({unit})',ylabel=f'仿真 ({unit})',title=title+'：v<0.5m/s持续至少1秒');ax.legend();ax.grid(alpha=.2)
    save(fig,figures,'05_stops')
    fig,axes=plt.subplots(3,2,figsize=(13,9))
    for row,(side,label) in enumerate(SIDES.items()):
        g=speed[speed.exit_side==side];x=(g.start_s+g.end_s)/2
        for suffix,color,name in [('obs',OBS,'实测'),('sim',SIM,'仿真')]:
            axes[row,0].plot(x,g['mean_speed_m_s_'+suffix],color=color,label=name)
            axes[row,1].plot(x,g['vehicle_seconds_'+suffix],color=color,label=name)
        axes[row,0].set(title=label+'：10秒内时间采样加权速度',ylabel='m/s')
        axes[row,1].set(title=label+'：对应车辆暴露量（不是流量）',ylabel='车辆·秒 / 10秒')
        for ax in axes[row]:clock(ax);ax.legend(fontsize=8)
    save(fig,figures,'06_speed_profiles')
    metrics=pd.DataFrame([{'指标':k,'数值':v} for k,v in result['metrics'].items()])
    metric_table=metrics.to_html(index=False,na_rep='NA（不可评价）',float_format=lambda x:f'{x:.4f}')
    status='运行有效，可作当前子集诊断' if result['valid'] else '运行无效：不得用已完成车辆的局部误差替代整体评分'
    images=''.join(f'<section><h2>{html.escape(p.stem)}</h2><a href="figures/{p.stem}.svg">SVG矢量图</a><img src="figures/{p.name}"></section>' for p in sorted(figures.glob('*.png')))
    body=f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>J2评价报告</title>
<style>body{{font:16px/1.6 "Microsoft YaHei",sans-serif;max-width:1250px;margin:30px auto;padding:0 20px;color:#24374a;background:#f4f6f8}}section{{background:white;padding:20px;margin:20px 0;border-radius:10px}}img{{max-width:100%;display:block}}table{{border-collapse:collapse}}td,th{{border:1px solid #ccd4dd;padding:6px 12px}}.note{{color:#9c431f}}</style>
<h1>J2 固定评价器报告</h1><p>{html.escape(status)}</p>
<p>运行目录：{html.escape(result['run_directory'])}</p>
<p>信号：{html.escape(result.get('signal') or '未知')}</p>
<pre>{html.escape(json.dumps(result.get('model_run'),ensure_ascii=False,indent=2))}</pre>
<p class="note">101辆南进口条件子集；不是完整J2。真实灯色尚未核验；本报告不等于行为参数标定成功。</p>
<p>协议：{result['protocol_id']}；主指标：后续96辆区间旅行时间MAE、分转向30秒驶出量MAE。初始5辆单列。总分权重尚未审核，当前不输出任意加权总分。</p>
<section><h2>指标摘要</h2>{metric_table}<p><a href="metrics.json">完整JSON／来源哈希</a> · <a href="per_vehicle.csv">逐车数据</a> · <a href="metrics_by_group.csv">分转向／初始车辆指标</a></p></section>
<section><h2>运行诊断</h2><pre>{html.escape(json.dumps(result['diagnostics'],ensure_ascii=False,indent=2))}</pre></section>{images}</html>'''
    (out/'report.html').write_text(body,encoding='utf-8')


def history_plot(path):
    path=Path(path)
    if not path.exists():return
    d=pd.read_csv(path)
    fig,axes=plt.subplots(2,1,figsize=(10,7))
    for (scenario,protocol),g in d.groupby(['scenario','protocol_sha256']):
        valid=g[g.valid==True]
        for ax,col,label in [(axes[0],'entry_travel_time_mae_s','旅行时间MAE (s)'),(axes[1],'movement_30s_count_mae_veh','分转向计数MAE (辆/30秒)')]:
            ax.plot(valid.iteration,valid[col],marker='o',label=f'{scenario} / {protocol[:6]}')
            ax.set(xlabel='运行序号（无效运行也占用序号）',ylabel=label);ax.grid(alpha=.2)
    for ax in axes:ax.legend()
    fig.suptitle('每次迭代分项误差；不同信号场景分别连线，不代表已开始自动优化')
    save(fig,path.parent,'iteration_metrics')
