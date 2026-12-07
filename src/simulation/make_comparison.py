"""南进口完整轨迹子集的诊断对比；不代表真实信号或标定结果。"""
from pathlib import Path
from functools import lru_cache
from datetime import datetime, timedelta
import argparse, csv, hashlib, json, math, os, shutil, subprocess, sys
import xml.etree.ElementTree as ET
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT = SCRIPT_DIR.parents[1]
HERE = ROOT/'outputs/archive/south_only/sim'
T0 = 1118935800000
T1 = T0 + 300000
BASE = T0  # 08:30:00 PDT; exact observed initial state, no assumed pre-roll
FONT = Path('C:/Windows/Fonts/msyh.ttc')
GATES = [('N', 'y', 165., 1, -1., 15.),
         ('W', 'x', -27., -1, 125., 145.),
         ('E', 'x', 25., 1, 110., 130.)]

def write_xml(element, name):
    ET.indent(element, space='  ')
    ET.ElementTree(element).write(HERE/name, encoding='utf-8', xml_declaration=True)

def dump_csv(name, rows, directory=None):
    if rows:
        with ((HERE if directory is None else directory)/name).open('w', encoding='utf-8-sig', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024), b''):h.update(b)
    return h.hexdigest()

def crossings(g, axis, value, sign, lateral_min, lateral_max):
    a=g[axis].to_numpy(); z=g['y' if axis=='x' else 'x'].to_numpy()
    t=g.global_time.to_numpy(); dt=np.diff(t)
    inds=np.where((sign*(a[:-1]-value)<0)&(sign*(a[1:]-value)>=0)&(dt==100))[0]
    found=[]
    for i in inds:
        alpha=(value-a[i])/(a[i+1]-a[i]); lateral=z[i]+alpha*(z[i+1]-z[i])
        if lateral_min<=lateral<=lateral_max:
            found.append((float(t[i]+alpha*dt[i]),int(i),float(alpha)))
    return found

def get_data():
    cache=HERE/'_s1_cache.pkl'
    if cache.exists():return pd.read_pickle(cache)
    cols=['vehicle_id','frame_id','global_time','global_x','global_y','v_vel',
          'v_length','v_width','v_class','lane_id','o_zone','d_zone','int_id','direction','movement']
    d=pd.read_csv(ROOT/'data/raw/trajectories.csv',usecols=cols)
    d=d[d.global_time-100*d.frame_id==1118935679900].copy()
    tf=json.loads((ROOT/'configs/network/coordinate_transform.json').read_text('utf-8'))
    xy=(d[['global_x','global_y']].to_numpy()-tf['global_origin_ft'])@np.array(tf['matrix'])+tf['sumo_offset_m']
    d['x']=xy[:,0];d['y']=xy[:,1]
    return d

def observed_heading(g):
    xy=g[['x','y']].rolling(5,center=True,min_periods=1).median()
    delta=(xy.shift(-3)-xy.shift(3)).fillna(xy.diff(3)).fillna(xy.shift(-3)-xy)
    valid=np.hypot(delta.x,delta.y)>=.25
    angles=pd.Series(np.arctan2(delta.y,delta.x),index=g.index).where(valid)
    return angles.ffill().bfill().fillna(math.pi/2)

def prepare():
    d=get_data(); selected=[]; exclusions=[]; samples=[]
    for ident,g in d.groupby('vehicle_id'):
        g=g.sort_values('global_time').copy()
        entries=crossings(g,'y',35,1,4,25)
        if not entries:
            a=g.iloc[0]
            if (a.global_time<T1 and g.global_time.max()>=T0 and
                4<a.x<25 and 35<a.y<107 and len(g)>1 and g.y.iloc[min(10,len(g)-1)]>a.y):
                exclusions.append({'trajectory':f'S1-{ident}','reason':'南进口内部首次出现，无y=35入口跨越记录'})
            continue
        en,i,alpha=entries[0]
        if en>=T1 or g.global_time.max()<T0:continue
        exits=[]
        for side,axis,value,sign,lo,hi in GATES:
            exits += [(tm,side,j,beta) for tm,j,beta in crossings(g,axis,value,sign,lo,hi) if tm>en]
        if not exits:
            exclusions.append({'trajectory':f'S1-{ident}','reason':'未观测到所规定出口跨越；提前结束或出口范围不完整'})
            continue
        ex,side,j,beta=min(exits)
        if ex<T0:continue
        seg=g.iloc[i:j+2]
        dt=np.diff(seg.global_time.to_numpy())/1000
        speed=np.hypot(np.diff(seg.x),np.diff(seg.y))/dt
        if not (np.all(dt==.1) and np.all(np.diff(seg.frame_id)==1) and np.all(speed<=35)):
            exclusions.append({'trajectory':f'S1-{ident}','reason':'入口至出口之间缺帧、时序异常或位置跳变>35m/s'})
            continue
        # 0.6-second displacement orientation; hold orientation while stationary.
        g['heading']=observed_heading(g)
        row=g.iloc[i]; r1=g.iloc[i+1]
        entry_speed=float((row.v_vel+alpha*(r1.v_vel-row.v_vel))*.3048)
        lane=int(row.lane_id)
        mapped=4-lane if lane in [1,2,3,4] else min(range(4), key=lambda k:abs([18.08,15.27,12.24,9.04][k]-float(row.x)))
        selected.append({'trajectory':f'S1-{ident}','vehicle_id':int(ident),'exit_side':side,
            'movement':{'N':'直行','W':'左转','E':'右转'}[side],
            'entry_time_s':(en-T0)/1000,'exit_time_s':(ex-T0)/1000,
            'initial_at_083000':bool(en<T0<=ex),'observed_entry_speed_m_s':entry_speed,
            'sumo_depart_speed_m_s':max(0,entry_speed),
            'depart_lane':mapped,'length_m':max(.5,float(row.v_length*.3048)),
            'width_m':max(.4,float(row.v_width*.3048)),
            'v_class':int(row.v_class),'sumo_vclass':{1:'motorcycle',2:'passenger',3:'truck'}[int(row.v_class)],
            'max_segment_speed_m_s':float(max(speed)), 'time_continuous_100ms':True})
        g=g[(g.global_time>=en)&(g.global_time<=ex)].copy()
        g['trajectory']=f'S1-{ident}'
        samples.append(g[['trajectory','global_time','x','y','v_vel','v_length','v_width','heading']])
    selected.sort(key=lambda z:z['entry_time_s'])
    if not selected:raise RuntimeError('No complete trajectories')
    assert len({v['trajectory'] for v in selected})==len(selected)
    dump_csv('complete_cohort.csv',selected);dump_csv('excluded_candidates.csv',exclusions)
    obs=pd.concat(samples).sort_values(['global_time','trajectory'])
    obs.to_csv(HERE/'observed_trajectories.csv',index=False,float_format='%.8f',encoding='utf-8-sig')
    cmd=[shutil.which('netconvert'),'--node-files',str(ROOT/'configs/network/j2.nod.xml'),
        '--edge-files',str(ROOT/'configs/network/j2.edg.xml'),
        '--connection-files',str(ROOT/'configs/network/j2.con.xml'),
        '--tls.default-type','static','--tls.cycle.time','90',
        '--no-turnarounds','true','--junctions.corner-detail','8',
        '--offset.disable-normalization','true','--output-file',str(HERE/'diagnostic.net.xml')]
    subprocess.run(cmd,check=True,capture_output=True,text=True)
    source=ET.parse(ROOT/'configs/network/j2.net.xml').getroot(); net=ET.parse(HERE/'diagnostic.net.xml').getroot()
    a={l.get('id'):(l.get('shape'),l.get('length')) for e in source.findall('edge') if not e.get('id').startswith(':') for l in e.findall('lane')}
    b={l.get('id'):(l.get('shape'),l.get('length')) for e in net.findall('edge') if not e.get('id').startswith(':') for l in e.findall('lane')}
    assert a==b,'Diagnostic signal rebuild changed ordinary lane geometry'
    routes=ET.Element('routes')
    for v in selected:
        ET.SubElement(routes,'vType',{'id':'type_'+v['trajectory'],'length':str(v['length_m']),
            'width':str(v['width_m']),'accel':'2.6','decel':'4.5','sigma':'0.5','tau':'1',
            'minGap':'2.5','maxSpeed':'30.48','speedFactor':'1','speedDev':'0','vClass':v['sumo_vclass']})
    for v in selected:
        dest={'N':'J2_N_out N_out','W':'J2_W_out','E':'J2_E_out'}[v['exit_side']]
        ET.SubElement(routes,'route',{'id':'route_'+v['trajectory'],'edges':'S_up S_in '+dest})
    write_xml(routes,'complete_cohort.rou.xml')
    config=ET.Element('configuration');inp=ET.SubElement(config,'input')
    ET.SubElement(inp,'net-file',{'value':'diagnostic.net.xml'});ET.SubElement(inp,'route-files',{'value':'complete_cohort.rou.xml'})
    t=ET.SubElement(config,'time');ET.SubElement(t,'begin',{'value':'0'});ET.SubElement(t,'end',{'value':'900'});ET.SubElement(t,'step-length',{'value':'0.1'})
    write_xml(config,'comparison.sumocfg')
    meta={'status':'完整轨迹子集诊断，未标定；非全交通流','selected_vehicles':len(selected),
        'movement_counts':pd.Series([v['movement'] for v in selected]).value_counts().to_dict(),
        'initial_cohort_vehicles':sum(v['initial_at_083000'] for v in selected),
        'vehicle_class_counts':pd.Series([v['sumo_vclass'] for v in selected]).value_counts().to_dict(),
        'excluded_candidates':len(exclusions),'entry_gate':{'y':35,'x_range':[4,25]},
        'exit_gates':GATES,'timezone':'America/Los_Angeles (PDT, UTC-7)',
        'window':'2005-06-16 08:30:00 <= entry < 08:35:00, plus complete initial vehicles',
        'simulation_time_origin_unix_ms':BASE,'comparison_time_origin_unix_ms':T0,
        'continuity_rules':'100ms time delta, frame delta 1, position-derived speed <=35m/s between boundary brackets',
        'signal':'netconvert生成90秒静态诊断信号；保留旧版08:29程序起点的相位；非真实配时',
        'initial_state':'08:30:00的5辆车按实测位置、朝向和速度一次性初始化；后续车辆只在入口首个采样点设定一次状态',
        'limitations':['只模拟所选南进口车辆，未纳入其他进口及被排除车辆，其交互影响缺失',
            '车型按官方v_Class映射：2=passenger、3=truck；车长车宽取实测值，行为参数未标定',
            '主路限速13.89m/s仍是占位；初始化/输入速度不截断，后续交给正常SUMO模型',
            '输入以0.1秒实测采样为准；插值跨线时刻与首个入场采样间差值单列，不作为标定成功指标',
            '完整指所规定断面之间记录完整，不声称录像中的整条旅程均完整',
            '轨迹朝向平滑仅用于车身绘制，不改变位置；35m/s为筛查阈值，不是测量真实性证明'],
        'source_sha256':{str(f.relative_to(ROOT)):sha(f) for f in [ROOT/'data/raw/trajectories.csv',ROOT/'configs/network/j2.net.xml',ROOT/'configs/network/coordinate_transform.json']},
        'netconvert_command':cmd}
    (HERE/'manifest.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
    print('Selected',len(selected),'initial',meta['initial_cohort_vehicles'],'movements',meta['movement_counts'],'excluded',len(exclusions),flush=True)

def post_entry_observations(directory, cohort):
    plan=pd.read_csv(directory/'input_states.csv').set_index('trajectory')
    by_vehicle={row.vehicle_id:row.trajectory for row in cohort.itertuples()}
    data=get_data()
    selected=data[data.vehicle_id.isin(by_vehicle)].copy()
    tracks=[]
    for vehicle_id,track in selected.groupby('vehicle_id'):
        ident=by_vehicle[vehicle_id]
        start=T0+int(plan.at[ident,'tick'])*100
        track=track.sort_values('global_time')
        track['heading']=observed_heading(track)
        samples=track[track.global_time>=start].copy()
        if samples.empty or samples.global_time.iloc[0]!=start:
            raise ValueError(f'Missing input sample for {ident} at {start}')
        samples['trajectory']=ident
        tracks.append(samples)
    if len(tracks)!=len(by_vehicle):
        raise ValueError('Raw S1 data does not cover every vehicle in the four-approach cohort')
    columns=['trajectory','vehicle_id','global_time','frame_id','x','y','v_vel','v_length','v_width','heading','lane_id']
    return pd.concat(tracks,ignore_index=True)[columns].sort_values(['global_time','trajectory'])


def paint_vehicle(draw,xy,s,x,y,a,length,width,speed):
    x-=length/2*math.cos(a);y-=length/2*math.sin(a)
    cx,cy=xy(x,y);f=np.array([math.cos(a),-math.sin(a)]);q=np.array([-f[1],f[0]])
    pts=[tuple(np.array([cx,cy])+i*length*s/2*f+j*width*s/2*q) for i,j in [(1,1),(1,-1),(-1,-1),(-1,1)]]
    color='#c23b35' if speed<.5 else '#ce8b1b' if speed<5 else '#007d83'
    draw.polygon(pts,fill=color,outline='#ffffff')


def render(signal_label=None, output_name=None, four_approaches=False, scenario_directory=None):
    import imageio_ffmpeg
    directory=ROOT/'outputs/experiments/four_approaches/sim' if four_approaches else HERE
    if scenario_directory is not None:
        directory=Path(scenario_directory).resolve()
    meta=json.loads((directory/'manifest.json').read_text('utf-8'))
    cohort=pd.read_csv(directory/'complete_cohort.csv')
    obs=post_entry_observations(directory,cohort) if four_approaches else pd.read_csv(directory/'observed_trajectories.csv')
    dims={r.trajectory:(r.length_m,r.width_m) for r in cohort.itertuples()}
    sim={};sim_events={};exited=set();net=ET.parse(directory/'diagnostic.net.xml').getroot()
    north_limit=meta['gates']['N']['entry'][1]+7 if four_approaches else 175.
    bounds=(-84.,28.,65.,north_limit) if four_approaches else (-40.,28.,40.,north_limit)
    bx0,by0,bx1,by1=bounds
    if four_approaches:
        obs.to_csv(directory/'post_entry_observed_trajectories.csv',index=False,
                   float_format='%.8f',encoding='utf-8-sig')
        obs=obs[obs.x.between(bx0,bx1)&obs.y.between(by0,by1)]
        entered=set()
        sim_after_exit=set()
        exit_gates={side:gate for side,*gate in meta['legacy_south_exit_gates']}
        observed_exit_times=cohort.set_index('trajectory').exit_time_s
        observed_after_exit=set(obs.loc[
            (obs.global_time-T0)/1000>obs.trajectory.map(observed_exit_times),'trajectory'])
        routes=cohort.set_index('trajectory')[['approach','exit_side']].to_dict('index')
    groups={int(k):g for k,g in obs.groupby(((obs.global_time-T0)/100).round().astype(int))}
    for _,e in ET.iterparse(directory/'simulation.fcd.xml',events=('end',)):
        if e.tag!='timestep':continue
        time=float(e.get('time'));visible=[]
        for v in e.findall('vehicle'):
            ident=v.get('id');x=float(v.get('x'));y=float(v.get('y'))
            if ident in exited:continue
            if four_approaches:
                entered.add(ident)
                if not (bx0<=x<=bx1 and by0<=y<=by1):continue
                route=routes[ident]
                side=route['exit_side']
                axis,value,sign,low,high=exit_gates[side] if route['approach']=='S' else meta['gates'][side]['exit']
                longitudinal,lateral=(x,y) if axis=='x' else (y,x)
                if sign*(longitudinal-value)>0 and low<=lateral<=high:
                    sim_after_exit.add(ident)
            else:
                if y>=165 or x<=-27 or x>=25:
                    exited.add(ident);sim_events[ident]=time
                    continue
                if y<35:continue
            visible.append((ident,x,y,float(v.get('speed')),math.radians(90-float(v.get('angle')))))
        if time>=0:sim[round(time*10)]=visible
        e.clear()
    if four_approaches:
        if entered!=dims.keys():
            raise ValueError(f'Missing simulated inputs: {sorted(dims.keys()-entered)}')
        last=max(max(groups),max(tick for tick,vehicles in sim.items() if vehicles))/10
    else:
        if set(sim_events)!=set(dims):
            raise ValueError(f'Missing simulated observation exits: {sorted(dims.keys()-sim_events.keys())}')
        last=max(float(cohort.exit_time_s.max()),max(sim_events.values()))
    end=math.ceil(last)+2;fps=10;speedup=4.;W,H=1600,1480 if four_approaches else 1100
    if four_approaches:
        H+=round(max(0.,north_limit-287.)*4)
    panels=[(24,178,788,H-116),(812,178,1576,H-116)]
    @lru_cache(maxsize=None)
    def font(n):
        return ImageFont.truetype(str(FONT),n)

    base=Image.new('RGB',(W,H),'#f4f6f8');draw=ImageDraw.Draw(base)
    title='J2 四进口交通流对比' if four_approaches else 'J2 南进口：完整轨迹子集对比'
    if four_approaches:
        counts=meta['by_approach']
        clock_offset=meta.get('controller_to_trajectory_clock_s',-28)
        signal_label=(f'{len(cohort)} 辆 · 南 {counts["S"]} / 北 {counts["N"]} / 西 {counts["W"]} / 东 {counts["E"]}'
                      f' · RSM 候选信号 {str(clock_offset).replace("-", "−")} 秒 · 未标定')
        a5_gain=meta.get('a5_rule_trial',{}).get('north_left_speed_gain')
        if meta.get('west_stopbar_trial'):
            signal_label += ' · 西进口停车线修订'
            if meta.get('garage_observed_queue_lanes'):
                signal_label += ' · 车库口连续排队对照'
        elif a5_gain is not None:
            signal_label += f' · A5 北左转提速换道 {a5_gain:g}'
        elif meta.get('north_lane_trial',{}).get('garage_queue_allowed') or meta.get('trial')=='isolate GAR keepClear':
            signal_label += ' · 车库接入口排队对照试验'
        elif meta.get('north_lane_trial'):
            signal_label += ' · 北左转分道对照试验'
        elif meta.get('repair_trial'):
            signal_label += ' · 放行与初始队列修订试验'
        elif north_limit>287.:
            signal_label += f' · 北进口入界 y={north_limit-7:g} 米'
        elif meta.get('north_queue_revision'):
            signal_label += ' · 北进口双左转接入修复版'
        elif meta.get('initial_queue_min_gap_overrides_m'):
            min_gap=next(iter(meta['initial_queue_min_gap_overrides_m'].values()))
            signal_label += f' · 北进口 3 辆最小净距 {min_gap:.2f} 米'
        elif meta['simulation_checks'].get('initial_lane_anchors'):
            signal_label += ' · 初始车道映射修复版'
        elif meta.get('east_west_green_start_review'):
            signal_label += ' · 四进口逐周期开绿试验'
        elif meta.get('per_cycle_green_start_review'):
            signal_label += ' · 南北逐周期开绿试验'
        elif 'south_green_start_delay_s' in meta and 'north_green_start_delay_s' in meta:
            signal_label += ' · 北进口／南直行延后试验'
        elif 'north_green_start_delay_s' in meta:
            signal_label += f' · 北进口延后 {meta["north_green_start_delay_s"]:g} 秒试验'
    draw.text((24,16),title,font=font(30),fill='#152637')
    draw.text((24,61),signal_label or '已对齐初始状态与采样输入 · 未标定 · 90秒假设信号 · 101辆完整子集',font=font(21),fill='#a52b28')
    draw.text((24,135),'实测轨迹重绘',font=font(25),fill='#152637')
    draw.text((812,135),'SUMO 仿真',font=font(25),fill='#152637')
    background=Image.open(ROOT/'data/external/historical_geometry/J2_orthorectified.png').convert('RGB')
    crop=background.crop(((bx0+100)/200*1600,max(0.,(300-by1)/300*2400),
                          (bx1+100)/200*1600,(300-by0)/300*2400))
    if by1>300.:
        missing_height=round((by1-300.)/300*2400)
        extended=Image.new('RGB',(crop.width,crop.height+missing_height),'#dce3e6')
        extended.paste(crop,(0,missing_height))
        crop=extended
    transforms=[]
    for L,T,R,B in panels:
        scale=min((R-L-24)/(bx1-bx0),(B-T-24)/(by1-by0));cx=(L+R)/2;cy=(T+B)/2
        def xy(x,y,cx=cx,cy=cy,s=scale):return(cx+(x-(bx0+bx1)/2)*s,cy-(y-(by0+by1)/2)*s)
        transforms.append((xy,scale))
        draw.rectangle((L,T,R,B),fill='#dce3e6',outline='#9baab5',width=1)
        left,top=xy(bx0,by1);right,bottom=xy(bx1,by0)
        pic=crop.resize((round(right-left),round(bottom-top)),Image.Resampling.LANCZOS)
        pic=Image.blend(pic,Image.new('RGB',pic.size,'white'),.33);base.paste(pic,(round(left),round(top)))
        draw=ImageDraw.Draw(base)
        road_layer=Image.new('RGBA',(R-L,B-T),(0,0,0,0))
        road_draw=ImageDraw.Draw(road_layer)
        for e in net.findall('edge'):
            if e.get('id').startswith(':'):continue
            for lane in e.findall('lane'):
                pts=[xy(*map(float,p.split(','))) for p in lane.get('shape').split()]
                road_draw.line([(x-L,y-T) for x,y in pts],fill='#86a6aa',width=1)
        base.paste(road_layer,(L,T),road_layer)
        draw=ImageDraw.Draw(base)
        if four_approaches:
            gatepts=[]
            for side,label in [('S','南入界'),('N','北入界'),('W','西入界'),('E','东入界')]:
                axis,value,_,low,high=meta['gates'][side]['entry']
                a,b=((value,low),(value,high)) if axis=='x' else ((low,value),(high,value))
                gatepts.append((a,b,label))
        else:
            gatepts=[((4,35),(25,35),'入口'),((-1,165),(15,165),'直行出口'),((-27,125),(-27,145),'左转出口'),((25,110),(25,130),'右转出口')]
        for a,b,label in gatepts:
            aa=xy(*a);bb=xy(*b);draw.line([aa,bb],fill='#225fc1',width=3)
            draw.text((min(aa[0],bb[0])+4,min(aa[1],bb[1])-22),label,font=font(15),fill='#123972',stroke_width=1,stroke_fill='white')
        if four_approaches:
            reference_gates={tuple(gate['exit']) for gate in meta['gates'].values()}
            reference_gates.update(tuple(gate) for gate in exit_gates.values())
            for axis,value,_,low,high in sorted(reference_gates):
                for start in np.arange(low,high,2):
                    stop=min(start+1,high)
                    a,b=((value,start),(value,stop)) if axis=='x' else ((start,value),(stop,value))
                    draw.line([xy(*a),xy(*b)],fill='#a96117',width=2)
            west_bar=meta.get('west_stopbar_trial')
            if west_bar:
                points=[xy(*point) for point in west_bar['points']]
                draw.line(points,fill='#7132a8',width=4)
                x,y=points[0]
                draw.text((x+5,y+4),'西停车线',font=font(15),fill='#7132a8',
                          stroke_width=1,stroke_fill='white')
            if L==panels[1][0]:
                for edge in net.findall('edge'):
                    if edge.get('to')!='J2' or (west_bar and edge.get('id')=='W_in'):continue
                    for lane in edge.findall('lane'):
                        x,y=xy(*map(float,lane.get('shape').split()[-1].split(',')))
                        draw.ellipse((x-4,y-4,x+4,y+4),fill='#7132a8',outline='white')
    draw.text((24,H-91),'红：<0.5 m/s   橙：0.5—5 m/s   青：≥5 m/s；两侧相同地图、范围、比例和时钟',font=font(19),fill='#263c4b')
    checks=meta['simulation_checks'] if four_approaches else {}
    teleport_times=[event[0] for event in checks.get('teleport_events',[])]
    note=('两侧绘制画面内已有记录的车辆，含仿真入界线上游等候车辆。蓝线为入界，棕虚线为观测断面，紫点为模型车道终点。'
          if four_approaches else '仅保留断面间连续完整的轨迹；其他车辆及交互缺失。08:35后仅延续展示所选车辆驶出。')
    draw.text((24,H-55),note,font=font(18),fill='#626d76')
    vehicle=paint_vehicle
    signal_ticks={}
    if signal_label and (directory/'actual_signal_states.csv').exists():
        signals=pd.read_csv(directory/'actual_signal_states.csv')
        signal_ticks={round(r.time_s*10):r.state for r in signals.itertuples()}
    ffmpeg=imageio_ffmpeg.get_ffmpeg_exe()
    # Keep the immutable before-change video; reruns get a separate visible file.
    default_name='04_four_approaches.mp4' if four_approaches else '03_rerun_90s_assumed_signal.mp4'
    video=Path(output_name) if output_name else ROOT/'outputs/videos'/default_name
    if not video.is_absolute():video=directory/video
    video.parent.mkdir(parents=True,exist_ok=True)
    render_target=video.with_suffix('.tmp.mp4') if four_approaches else video
    cmd=[ffmpeg,'-y','-f','rawvideo','-vcodec','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}',
        '-r',str(fps),'-i','-','-an','-c:v','libx264','-preset','fast','-crf','20',
        '-pix_fmt','yuv420p','-movflags','+faststart',str(render_target)]
    times=np.arange(0,end+1e-8,speedup/fps)
    with (directory/'encoder.log').open('w') as log:
        proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stderr=log)
        try:
            for idx,time in enumerate(times):
                frame=base.copy();dd=ImageDraw.Draw(frame);tick=round(time*10)
                clock=(datetime(2005,6,16,8,30)+timedelta(seconds=int(time))).strftime('%H:%M:%S')
                if meta.get('per_cycle_green_start_review'):
                    clock+=f'.{tick%10}'
                dd.text((1140,20),clock+f' PDT  |  {speedup:g}×',font=font(25),fill='#152637')
                if signal_ticks:
                    state=signal_ticks.get(tick,signal_ticks[max(signal_ticks)])
                    for j,(label,link) in enumerate([('南直',11),('南左',14),('北直',1),('北左',4),('东直',7),('西直',17)]):
                        x=24+j*120
                        color={'G':'#139746','g':'#139746','y':'#d9940c','r':'#c53b35'}.get(state[link],'#777777')
                        dd.ellipse((x,96,x+17,113),fill=color)
                        dd.text((x+23,92),label,font=font(18),fill='#263c4b')
                    dd.text((775,92),'灯色为模型控制状态；右转采用保守放行假设',font=font(17),fill='#a52b28')
                counts=[0,0]
                group=groups.get(tick)
                if group is not None:
                    xy,s=transforms[0]
                    for v in group.itertuples():
                        vehicle(dd,xy,s,v.x,v.y,v.heading,v.v_length*.3048,v.v_width*.3048,v.v_vel*.3048);counts[0]+=1
                xy,s=transforms[1]
                for ident,x,y,v,a in sim.get(tick,[]):
                    length,width=dims[ident];vehicle(dd,xy,s,x,y,a,length,width,v);counts[1]+=1
                for panel,count in zip(panels,counts):
                    dd.rectangle((panel[0]+5,panel[1]+5,panel[0]+240,panel[1]+40),fill='white')
                    dd.text((panel[0]+12,panel[1]+9),f'范围内车辆：{count}',font=font(19),fill='#152637')
                recent_teleports=sum(when<=time<when+12 for when in teleport_times)
                if recent_teleports:
                    dd.text((1080,150),f'SUMO 记录到 {recent_teleports} 次车辆瞬移',font=font(18),fill='#a52b28')
                if idx==0:frame.save(directory/'initial_state_comparison.png')
                if idx==min(len(times)-1,round(45*fps/speedup)):frame.save(directory/'preview.png')
                proc.stdin.write(frame.tobytes())
                if idx%250==0:print(f'Rendering {idx}/{len(times)} frames',flush=True)
        finally:proc.stdin.close()
        if proc.wait(timeout=120):raise RuntimeError('FFmpeg failed')
    if four_approaches:
        render_target.replace(video)
    meta['video']={'file':os.path.relpath(video,directory).replace('\\','/'),'workspace_path':os.path.relpath(video,ROOT).replace('\\','/'),'bytes':video.stat().st_size,'sha256':sha(video),'fps':fps,'speedup':speedup,'frames':len(times),'real_seconds_shown':float(times[-1]),'video_seconds':len(times)/fps,'width':W,'height':H}
    if four_approaches:
        meta['video']['display_scope']='Recorded samples in a shared viewport, including simulated upstream insertions and samples beyond observation exits'
        meta['video']['observed_vehicles_visible_beyond_observation_exit']=len(observed_after_exit)
        meta['video']['simulated_vehicles_visible_beyond_observation_exit']=len(sim_after_exit)
    else:
        rows=[]
        for v in cohort.itertuples():rows.append({'trajectory':v.trajectory,'movement':v.movement,'observed_exit_s':v.exit_time_s,'simulated_exit_s':sim_events[v.trajectory],'exit_time_difference_s':sim_events[v.trajectory]-v.exit_time_s})
        dump_csv('exit_time_diagnostic.csv',rows,directory)
        meta['video']['all_101_simulated_vehicles_crossed_exit']=True
    meta['artifacts_sha256']={name:sha(directory/name) for name in ['complete_cohort.csv','complete_cohort.rou.xml','diagnostic.net.xml','simulation.fcd.xml','observed_trajectories.csv']}
    (directory/'manifest.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
    print('VIDEO',video,'frames',len(times),'seconds',len(times)/fps,flush=True)

def simulate():
    sys.path.insert(0, str(ROOT / 'src/reconstruction/demand'))
    from initialize_observed import simulate_aligned
    simulate_aligned()

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--stage',choices=['all','prepare','simulate','render'],default='all')
    parser.add_argument('--four-approaches',action='store_true',help='Render the existing four-approach run')
    parser.add_argument('--scenario-directory',type=Path,help='Four-approach run directory')
    parser.add_argument('--output-video',type=Path,help='Destination for the rendered MP4')
    args=parser.parse_args()
    if args.four_approaches and args.stage!='render':
        parser.error('--four-approaches requires --stage render')
    if args.scenario_directory and not args.four_approaches:
        parser.error('--scenario-directory requires --four-approaches')
    if args.stage in ['all','prepare']:prepare()
    if args.stage in ['all','simulate']:simulate()
    if args.stage in ['all','render']:
        render(four_approaches=args.four_approaches,scenario_directory=args.scenario_directory,
               output_name=args.output_video.resolve() if args.output_video else None)
