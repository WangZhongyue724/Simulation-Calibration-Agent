import json
from pathlib import Path
import gzip
import xml.etree.ElementTree as ET
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties, fontManager
import numpy as np
import pandas as pd
from corridor.reconstruction.traffic_replay import FEET, read_observations

R=Path('corridor/review')
B=R/'corridor_repair_20261130'
O=B/'stage_figures_20261201'
FONT='C:/Windows/Fonts/msyh.ttc'
fontManager.addfont(FONT)
plt.rcParams.update({'font.family':FontProperties(fname=FONT).get_name(),'axes.unicode_minus':False,
                     'axes.spines.top':False,'axes.spines.right':False,'axes.axisbelow':True})
STAGES=['路网重建','需求与初始状态','信号配时','运行安全与对齐','行为表现','独立验证与重现性']
index={s:[] for s in STAGES}
trial=json.loads((B/'selected_trial.json').read_text())['trial']

def draw(s,key,title,unit,x,series,note='',line=False):
    folder=O/f'{s:02d}'
    folder.mkdir(parents=True,exist_ok=True)
    f,ax=plt.subplots(figsize=(max(9,min(18,len(x)*.51)) if not line else 10,4.7),layout='constrained')
    pos=np.arange(len(x)); w=.8/len(series)
    palette={'实测':'#253b53','当前仿真':'#087c79','旧版仿真':'#a5afbc'}
    for i,(label,v) in enumerate(series.items()):
        c=palette.get(label,['#253b53','#087c79','#b75e17','#8695a7'][i%4])
        if line:
            ax.plot(x,v,label=label,color=c,ls='--' if i==2 else '-',lw=1.7)
        else:
            b=ax.bar(pos+(i-(len(series)-1)/2)*w,v,w*.92,color=c,label=label)
            if len(pos)<=16: ax.bar_label(b,fmt='%.2g',fontsize=8,padding=3)
    if not line: ax.set_xticks(pos,x,rotation=30 if len(pos)>5 else 0,ha='right' if len(pos)>5 else 'center')
    ax.set_title(title,loc='left',fontsize=15,fontweight='bold',pad=14)
    ax.set_ylabel(unit); ax.grid(axis='y',color='#e1e8ef'); ax.margins(y=.25)
    ax.legend(frameon=False,fontsize=9)
    if note: f.supxlabel(note,fontsize=9)
    path=folder/f'{key}.png'
    f.savefig(path,dpi=145,facecolor='white'); plt.close(f)
    index[STAGES[s-1]].append((title,path.relative_to(O).as_posix()))

def data(name):
    a=pd.read_csv(B/f'{name}.csv')
    return a[a.seed.eq(42)].sort_values('period')

g=json.loads((R/'geometry_connectivity_check.json').read_text(encoding='utf-8'))
a=[(f'{j}-{d}',v) for j,directions in g['approach_lane_counts'].items() for d,v in directions.items()]
draw(1,'lane_count','进口车道数','车道',[k for k,v in a],{'历史参考':[v['reference'] for k,v in a],'当前仿真':[v['model'] for k,v in a]})
for key,title,ref,sim in [('observed_crossings','已分类实测过口事件覆盖','classified_crossings','covered_classified_crossings')]:
    t=g[key]
    draw(1,key,title,'次',list(t),{'实测':[v[ref] for v in t.values()],'模型覆盖':[v[sim] for v in t.values()]})
t=g['turn_reachability']
draw(1,'turns','常规转向可达性','转向数',list(t),{'参考转向':[len(v) for v in t.values()],'模型可达':[sum(v.values()) for v in t.values()]})
a=pd.DataFrame(g['centerline_alignment']).query('frames >= 100')
draw(1,'centerline','实测轨迹到同向模型车道中心线的横向偏差','米',a.section.astype(str)+' '+a.direction,
     {'均值':a.mae_m,'P50':a.p50_m,'P95':a.p95_m},'剔除不足 100 帧的分组。')
t=json.loads((R/'stopline_validation/stopline_geometry.json').read_text(encoding='utf-8'))
t={k:v['max_after_m'] for k,v in t.items() if v['max_after_m'] is not None}
draw(1,'stopline','模型停车线与登记历史参考的最大偏移','米',list(t),{'最大偏移':list(t.values())},'部分参考来自标线代理。')
a=pd.read_csv(R/'stopline_validation/per_lane_head_review.csv').groupby('approach')[['diagnostic_median_absolute_m','diagnostic_p90_absolute_m']].max().dropna(how='all')
draw(1,'head','实测停稳首车车头到模型停车线的偏差','米',a.index,{'各车道中位数的最大值':a.iloc[:,0],'各车道 P90 的最大值':a.iloc[:,1]},'首车样本的现场红灯时间未核实。')
t=g['turn_bays']; draw(1,'bay','转向储车段模型长度','米',list(t),{'长度字段':[v.get('sim_length_m',v.get('sim_lane_length_m')) for v in t.values()],'模型中心线弧长':[v['shape_arc_length_m'] for v in t.values()]},'历史储车段长度缺失。')
t=g['neighbor_spacing']; draw(1,'spacing','相邻路口模型有效间距','米',list(t),{'北向':[v['NB'] for v in t.values()],'南向':[v['SB'] for v in t.values()]},'历史有效间距缺失。')

S=data('safety_and_presence'); P=['第一段','第二段']
draw(2,'entries','实测输入与实际入场数','辆',P,{'实测':S.after_demand,'当前仿真':S.after_inserted})
draw(2,'ramp_delay','J1 东侧匝道插入延迟 P95','秒',P,{'旧版仿真':S.j1_depart_delay_p95_before_s,'当前仿真':S.j1_depart_delay_p95_after_s})
signals=data('signal_alignment')
for right,title in [(False,'非右转'),(True,'右转')]:
    s=signals[signals.right_turn.eq(right)&signals.model_lamp_at_observed_crossing.eq('red')]
    keys=pd.MultiIndex.from_product([[1,2],['J1','J2','J3','J4']])
    vals={v:s[s.version.eq(v)].groupby(['period','junction'])['count'].sum().reindex(keys,fill_value=0) for v in ['before','after']}
    draw(3,f'red_{int(right)}',f'实测过线时模型为红灯｜{title}','次',[f'{j} {P[p-1]}' for p,j in keys],
         {'旧版仿真':vals['before'],'当前仿真':vals['after']},'使用模型灯态，现场同钟灯色缺失。')
for key,title,unit in [('collisions','碰撞','次'),('teleports','传送','次'),('completed','窗口内抵达模型路线终点','辆')]:
    draw(4,key,title,unit,P,{'旧版仿真':S[f'before_{key}'],'当前仿真':S[f'after_{key}']},'以 SUMO 运行日志和车辆结果统计。')
j=data('junction_comparison').sort_values(['period','junction'])
names=j.junction+' '+j.period.map({1:P[0],2:P[1]})
draw(4,'coverage','过线配对覆盖率','百分比',names,{'旧版仿真':j.crossing_coverage_before*100,'当前仿真':j.crossing_coverage_after*100})
for k,title in [('mae','平均绝对误差'),('p95','绝对误差 P95')]:
    draw(5,k,f'逐路口过线时间{title}','秒',names,{'旧版仿真':j[f'{k}_before_s'],'当前仿真':j[f'{k}_after_s']},'使用两版均成功配对的同一批实测车辆。')
vehicles=[]
for p in (1,2):
    run=B/'trials'/trial/'seed42'/f'period{p}'
    vehicles.append(pd.read_csv(run/'vehicle_input_audit.csv').assign(period=p))
    v=pd.read_csv(run/'presence_timeseries.csv')
    v=v.groupby(v.tick//100).mean(numeric_only=True)
    draw(4,f'presence_{p}',f'第 {p} 段全线在场车辆数','辆',v.index/6,
         {'实测':v.observed,'当前仿真':v.sim_all,'当前仿真（在实测首末帧内）':v.sim_within_observed_lifetime},
         '横轴为开始后的分钟。每 10 秒取均值。',line=True)
    draw(4,f'life_{p}',f'第 {p} 段实测首末帧以外的仿真车辆','辆',v.index/6,
         {'早于实测首帧':v.sim_only_before_first,'晚于实测末帧':v.sim_only_after_last},
         '横轴为开始后的分钟。每 10 秒取均值。',line=True)
    q=data('approach_queue_comparison').query('period == @p')
    draw(5,f'queue_{p}',f'第 {p} 段各进口停车车辆数 P95','辆',q.approach_edge,
         {'实测':q.observed_stop_p95_after,'当前仿真':q.sim_stop_p95_after,'当前仿真（在实测首末帧内）':q.sim_observed_lifetime_stop_p95_after})
    draw(5,f'queue_mae_{p}',f'第 {p} 段各进口停车车辆数 MAE','辆',q.approach_edge,
         {'旧版仿真':q.stop_count_mae_before,'当前仿真':q.stop_count_mae_after})
    m=data('movement_comparison').query('period == @p and fixed_pairs > 0')
    tag=m.junction+' '+m.movement
    draw(5,f'turn_mae_{p}',f'第 {p} 段各转向过线时间 MAE','秒',tag,{'旧版仿真':m.mae_before_s,'当前仿真':m.mae_after_s})
    draw(5,f'early_late_{p}',f'第 {p} 段各转向提前或滞后至少 60 秒','辆',tag,{'提前':m.early_60_after,'滞后':m.late_60_after})
    a=pd.read_csv(run/'paired_stopline_crossings.csv').dropna(subset=['simulated_s'])
    x=np.arange(0,{1:1020,2:900}[p]+1,10)
    for junction,c in a.groupby('junction'):
        draw(5,f'flow_{p}_{junction}',f'第 {p} 段 {junction} 同车累计过线量','次',x,
             {'实测':np.searchsorted(np.sort(c.observed_s),x,side='right'),'当前仿真':np.searchsorted(np.sort(c.simulated_s),x,side='right')},
             '横轴为开始后的秒数。实测与仿真使用同一批配对车辆。',line=True)
    travel=[]
    for order,direction in [(('J1','J2','J3','J4'),'SN'),(('J4','J3','J2','J1'),'NS')]:
        straight=a[a.movement.eq(direction)]
        for upstream,downstream in zip(order,order[1:]):
            left=straight[straight.junction.eq(upstream)][['vehicle_id','observed_s','simulated_s']]
            right=straight[straight.junction.eq(downstream)][['vehicle_id','observed_s','simulated_s']]
            pair=left.merge(right,on='vehicle_id',suffixes=('_start','_end'),validate='one_to_one')
            obs=pair.observed_s_end-pair.observed_s_start
            sim=pair.simulated_s_end-pair.simulated_s_start
            valid=obs.gt(0)&sim.gt(0)
            if valid.any():
                travel.append((f'{upstream} → {downstream}（{valid.sum()}）',obs[valid].mean(),
                               sim[valid].mean(),(sim[valid]-obs[valid]).abs().mean()))
    travel=pd.DataFrame(travel,columns=['segment','observed','simulated','mae'])
    draw(5,f'travel_{p}',f'第 {p} 段相邻路口同车直行平均行程时间','秒',travel.segment,
         {'实测':travel.observed,'当前仿真':travel.simulated},'以两个停车线过线时刻相减。括号内为配对车辆数。')
    draw(5,f'travel_mae_{p}',f'第 {p} 段相邻路口直行行程时间 MAE','秒',travel.segment,
         {'行程时间 MAE':travel.mae},'以两个停车线过线时刻相减。括号内为配对车辆数。')
v=pd.concat(vehicles); d=v.groupby('period').depart_delay_s
draw(2,'delay','当前版本插入延迟','秒',P,{'均值':d.mean(),'P95':d.quantile(.95),'最大值':d.max()})
a=v.groupby('observed_class').size().reindex([1,2,3])
classes={'motorcycle':1,'passenger':2,'truck':3}
actual={i:0 for i in classes.values()}
for p in (1,2):
    for node in ET.parse(B/'trials'/trial/'seed42'/f'period{p}'/'traffic.rou.xml').getroot().findall('vType'):
        actual[classes[node.get('vClass')]]+=1
draw(2,'type','两段输入车型构成','辆',['摩托车','乘用车','重型车'],{'实测':a,'当前仿真':list(actual.values())})

observations=read_observations()
motion=[]
for p,epoch in enumerate(sorted(observations.recording.unique()),1):
    run=B/'trials'/trial/'seed42'/f'period{p}'
    raw=observations.loc[observations.recording.eq(epoch)&observations.tick.mod(2).eq(0),
                         ['vehicle_id','tick','sumo_lane','x','y','v_vel']]
    rows=[]
    with gzip.open(run/'simulation.fcd.xml.gz','rb') as stream:
        for _,node in ET.iterparse(stream,events=('end',)):
            if node.tag!='timestep':
                continue
            tick=round(float(node.get('time'))*10)
            rows.extend((int(car.get('id').split('_')[-1]),tick,car.get('lane'),float(car.get('x')),
                         float(car.get('y')),float(car.get('speed'))) for car in node)
            node.clear()
    sim=pd.DataFrame(rows,columns=['vehicle_id','tick','sumo_lane','x','y','speed'])
    pair=raw.merge(sim,on=['vehicle_id','tick','sumo_lane'],suffixes=('_obs','_sim'))
    pair['edge']=pair.sumo_lane.str.rsplit('_',n=1).str[0]
    pair['observed_speed']=pair.v_vel*FEET
    pair['speed_error']=pair.speed.sub(pair.observed_speed).abs()
    pair['position_square']=pair.x_sim.sub(pair.x_obs)**2+pair.y_sim.sub(pair.y_obs)**2
    group=pair.groupby('edge').agg(pairs=('speed','size'),observed=('observed_speed','mean'),
                                   simulated=('speed','mean'),speed_mae=('speed_error','mean'),
                                   position_mse=('position_square','mean'))
    group['position_rmse']=group.position_mse.pow(.5)
    motion.append(group.reset_index().assign(period=p))
    approaches=data('approach_queue_comparison').query('period == @p').approach_edge
    group=group.reindex(approaches).dropna(how='all')
    note='仅配对同一车辆、同一帧、同一车道。'
    draw(5,f'speed_{p}',f'第 {p} 段各进口平均速度','米/秒',group.index,
         {'实测':group.observed,'当前仿真':group.simulated},note)
    draw(5,f'speed_mae_{p}',f'第 {p} 段各进口速度 MAE','米/秒',group.index,{'速度 MAE':group.speed_mae},note)
    draw(5,f'position_rmse_{p}',f'第 {p} 段各进口车头位置 RMSE','米',group.index,
         {'位置 RMSE':group.position_rmse},note+'位置误差使用二维距离。')
pd.concat(motion,ignore_index=True).to_csv(O/'paired_motion_by_edge.csv',index=False)
a=pd.read_csv(B/'junction_comparison.csv').pivot(index=['period','junction'],columns='seed',values='mae_after_s')
draw(6,'seeds','三种子过线时间 MAE','秒',[f'{k} {P[p-1]}' for p,k in a.index],{f'种子 {s}':a[s] for s in a.columns},
     '两段开发窗口。独立留出结果尚缺。')
lines=['# 四路口逐项评价图','','每个文件只显示一个指标。动态比较用种子 42，三种子复核图单独标注。','']
for stage, items in index.items():
    lines += [f'## {stage}','']+[f'- [{title}]({path})' for title,path in items]+['']
lines += ['## 数据口径与缺口','',
          '- [逐路段同车同帧同车道速度和位置数据](paired_motion_by_edge.csv)',
          '- 路网图使用已登记历史核查。现场灯色、历史储车长度及历史间距缺独立真值。',
          '- 全线入口完整跨越、首帧重叠、近口车道匹配、净空档、车头时距和独立留出暂无统一结果。']
(O/'README.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
print(sum(map(len,index.values())), 'figures')
