"""Fit a finite, RSM-constrained signal replay for the four corridor junctions."""

import argparse
from collections import defaultdict
import hashlib
import itertools
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from corridor.reconstruction.audit_corridor import PORTS
from corridor.reconstruction.build_corridor import ROOT, points, raw_tracks, save
from corridor.reconstruction.stopline_review import EVIDENCE


BASE = ROOT/'corridor'
REFERENCE = BASE/'sources/signal_phase_reference.json'
DAY_BEGIN = 8*3600+24*60
DAY_END = 9*3600+6*60
TICK = 10
N_TICKS = (DAY_END-DAY_BEGIN)*TICK
END_GUARD_S = 6.4


def grid(time):
    return np.rint((np.asarray(time)-DAY_BEGIN)*TICK).astype(int).clip(0,N_TICKS)


def civil(epoch):
    return (np.asarray(epoch)/1000 - 7*3600) % 86400


def rsm_rows(controller):
    rows=[]
    path=EVIDENCE/f'RSM{controller:03d}-061605.txt'
    for line in path.read_text(errors='replace').splitlines():
        parts=line.split()
        if len(parts)!=12 or not re.fullmatch(r'\d\d:\d\d:\d\d',parts[0]):
            continue
        h,m,s=map(int,parts[0].split(':'))
        second=h*3600+m*60+s
        if DAY_BEGIN-240<=second<=DAY_END+240 and all(p.isdigit() for p in parts[1:]):
            rows.append(dict(time=second,plan=int(parts[1]),cycle=int(parts[2]),
                             controller_offset=int(parts[3]),greens=np.r_[0,list(map(int,parts[4:]))]))
    if len(rows)<10:
        raise ValueError(f'Insufficient RSM rows for controller {controller}')
    return rows


def road_links(network):
    root=ET.parse(network).getroot()
    ref=json.loads((network.parent/'corridor_geometry_reference.json').read_text('utf-8'))
    ports={**ref['ports'],**PORTS}
    lanes={x.get('id'):points(x.get('shape')) for x in root.findall('edge/lane')}
    by_junction={}
    by_via={}
    for junction,arms in ports.items():
        origins={edges[0]:arm for arm,edges in arms.items()}
        targets={edges[1]:arm for arm,edges in arms.items() if edges[1]}
        stage=[]
        for c in root.findall(f"./connection[@tl='{junction}']"):
            src,dst=c.get('from'),c.get('to')
            via=c.get('via')
            index=int(c.get('linkIndex'))
            if index!=sum(map(int,via.split('_')[-2:])):
                raise ValueError(f'Unexpected request/link ordering at {junction}: {via}')
            lane=f"{src}_{c.get('fromLane')}"
            shape=lanes[lane]
            heading=shape[-1]-shape[-2]
            move=origins[src]+targets[dst]
            rule=dict(junction=junction,movement=move,index=index,src=src,dst=dst,
                      lane=lane,via=via,point=shape[-1],direction=heading/np.linalg.norm(heading))
            stage.append(rule)
            by_via[via]=rule
        requests=root.findall(f"./junction[@id='{junction}']/request")
        foes=np.array([[flag=='1' for flag in req.get('foes')[::-1]] for req in
                       sorted(requests,key=lambda item:int(item.get('index')))])
        by_junction[junction]=(sorted(stage,key=lambda x:x['index']),foes|foes.T)
    return by_junction,by_via


def observed_events(network,mapping):
    junctions,via=road_links(network)
    track=pd.read_csv(mapping,usecols=['recording','vehicle_id','global_time','frame_id','x','y',
                                        'sumo_lane','sumo_edge','distance_m'])
    speeds=raw_tracks()[['recording','vehicle_id','frame_id','v_vel']]
    track=track.merge(speeds,on=['recording','vehicle_id','frame_id'],validate='one_to_one')
    track=track.sort_values(['recording','vehicle_id','frame_id']).reset_index(drop=True)
    seconds=civil(track.global_time.to_numpy())
    positions=track[['x','y']].to_numpy()
    velocity=track.v_vel.to_numpy()*.3048
    vlane=track.sumo_lane.fillna('').to_numpy()
    vedge=track.sumo_edge.fillna('').to_numpy()
    vrec=track.recording.to_numpy()
    vvid=track.vehicle_id.to_numpy()
    quality=track.distance_m.to_numpy()
    event=[]
    for i in np.flatnonzero(track.sumo_lane.isin(via)&track.sumo_lane.ne(track.sumo_lane.shift())):
        rule=via[vlane[i]]
        if i==0 or vedge[i-1]!=rule['src'] or vrec[i]!=vrec[i-1] or vvid[i]!=vvid[i-1]:
            continue
        if seconds[i]-seconds[i-1]>.5 or quality[i] > 2.5 or quality[i-1]>2.5:
            continue
        left,right=max(0,i-12),min(len(track),i+14)
        seq=np.arange(left,right)
        seq=seq[(vrec[seq]==vrec[i])&(vvid[seq]==vvid[i])]
        longitudinal=(positions[seq]-rule['point'])@rule['direction']
        hit=np.flatnonzero((longitudinal[:-1]<=0)&(longitudinal[1:]>0)&
                           (np.diff(seconds[seq])<=.5)&(np.diff(seconds[seq])>0))
        if not len(hit):
            continue
        a=hit[np.argmin(abs(seq[hit]-i))]
        q=seq[a]
        crossing=seconds[q]+(seconds[q+1]-seconds[q])*(-longitudinal[a])/(
            longitudinal[a+1]-longitudinal[a])
        # The next external edge must agree when visible; a clipped tail is tracked separately.
        online=np.arange(i,min(len(track),i+250))
        online=online[(vrec[online]==vrec[i])&(vvid[online]==vvid[i])]
        exits=online[(vedge[online]!='') & (vedge[online]!=rule['src']) &
                     np.array([not name.startswith(':') for name in vedge[online]])]
        if len(exits) and vedge[exits[0]]!=rule['dst']:
            continue
        history=np.arange(max(0,q-100),q)
        d=(positions[history]-rule['point'])@rule['direction']
        stop=(vvid[history]==vvid[i])&(vrec[history]==vrec[i])&(vedge[history]==rule['src'])&(
              velocity[history]<=.5)&(d>=-12)&(d<.15)
        stopped=history[stop]
        waiting=False
        if len(stopped)>=10:
            breaks=np.r_[True,np.diff(stopped)!=1]
            start=np.flatnonzero(breaks)
            waiting=bool(np.any(np.diff(np.r_[start,len(stopped)])>=10))
        event.append(dict(junction=rule['junction'],movement=rule['movement'],link_index=rule['index'],
                          vehicle_id=int(vvid[i]),recording=int(vrec[i]),local_s=float(crossing),
                          queued=waiting,exit_verified=bool(len(exits)),speed_m_s=float(velocity[q])))
    result=pd.DataFrame(event).sort_values('local_s')
    result=result.drop_duplicates(['recording','vehicle_id','junction','movement'])
    return result,junctions,sorted(track.recording.unique())


def compile_timing(rows,ref,offset,shift,order,placement):
    green=np.zeros((9,N_TICKS),dtype=bool)
    windows=[]
    changes=[]
    correction=offset-ref['controller_minus_trajectory_clock_s']
    clr={int(k):v for k,v in ref['phase_clearance_s'].items()}
    for i,r in enumerate(rows):
        ii=i+shift
        if not 0<=ii<len(rows):
            continue
        source=rows[ii]
        durations=source['greens']
        end=r['time']+correction
        beginning=end-r['cycle']
        available={}
        for p in (2,6):
            if p in clr and durations[p]>0:
                available[p]=(max(beginning,end-durations[p]),end)
        for p,successor in [(1,2),(5,6)]:
            if p in clr and durations[p]>0 and successor in available:
                stop=available[successor][0]-sum(clr[p])
                available[p]=(max(beginning,stop-durations[p]),stop)
        side_phases=[p for p in order if durations[p]>0]
        if side_phases:
            side_start=beginning+max(sum(clr[p]) for p in (2,6) if p in clr)
            boundary=min((a for a,b in available.values() if b>a),default=end)
            capacity=max(0.,boundary-side_start-sum(sum(clr[p]) for p in side_phases))
            requested=sum(durations[p] for p in side_phases)
            scale=min(1.,capacity/requested)
            if placement=='late':
                side_start+=max(0.,capacity-requested)
            for p in side_phases:
                side_end=side_start+scale*durations[p]
                available[p]=(side_start,side_end)
                side_start=side_end+sum(clr[p])
        for p in clr:
            if p==8:
                continue  # Concurrent pedestrian phase, outside vehicle replay.
            a,b=available.get(p,(end,end))
            lo,hi=grid(a),grid(b)
            if hi>lo:
                green[p,lo:hi]=True
                windows.append(dict(cycle_end_local_s=end,source_rsm_local_s=source['time'],
                                    phase=p,start_local_s=lo/TICK+DAY_BEGIN,end_local_s=hi/TICK+DAY_BEGIN,
                                    rsm_reported_duration_s=int(durations[p]),candidate_green_s=(hi-lo)/TICK))
            if 8*3600+28*60<=end<9*3600 and durations[p]>0:
                changes.append(abs(max(0,b-a)-durations[p]))
    yellow=np.zeros_like(green)
    for p,(y,_) in clr.items():
        ends=np.flatnonzero(green[p,:-1]&~green[p,1:])+1
        for end in ends:
            yellow[p,end:end+round(y*TICK)]=True
        yellow[p]&=~green[p]
    return green,yellow,windows,float(np.mean(changes)) if changes else 0.


def movement_state(green,yellow,phases):
    g=np.any(green[phases],axis=0)
    y=np.any(yellow[phases],axis=0)&~g
    return g,y


def classify(events,green,yellow,ref,tolerance,response):
    result=events.copy()
    result['candidate_color']='unclassified'
    result['lead_error_s']=np.nan
    result['green_window_open_local_s']=np.nan
    result['tail_to_green_end_s']=np.nan
    for movement,indices in events.groupby('movement').groups.items():
        g,y=movement_state(green,yellow,ref['movement_phase'][movement])
        selected=events.loc[indices]
        ix=grid(selected.local_s).clip(0,N_TICKS-1)
        delta=round(tolerance*TICK)
        # Keep near-boundary events apart from interior red contradictions.
        nearby=np.zeros(len(ix),dtype=bool)
        for d in range(-delta,delta+1):
            nearby|=(g|y)[(ix+d).clip(0,N_TICKS-1)]
        result.loc[indices,'candidate_color']=np.select([g[ix],y[ix],nearby],
                                                        ['green','yellow','edge_tolerance'],default='red')
        on=np.flatnonzero(g&~np.r_[False,g[:-1]])
        off=np.flatnonzero(~g&np.r_[False,g[:-1]])
        if not len(on):
            continue
        local=on/TICK+DAY_BEGIN
        values=selected.local_s.to_numpy()
        which=np.searchsorted(local,values,side='right')-1
        tail_end=np.r_[off,N_TICKS][:len(on)]/TICK+DAY_BEGIN
        end=tail_end[which.clip(0,len(on)-1)]
        valid=(which>=0)&(values<end+tolerance)&(values>=local[which.clip(0,len(on)-1)])
        result.loc[indices,'green_window_open_local_s']=np.where(valid,local[which.clip(0,len(on)-1)],np.nan)
        result.loc[indices,'tail_to_green_end_s']=np.where(valid,end-values,np.nan)
        # One first queued discharge per distinct activation. Exclude activations
        # at the boundaries of the search window.
        q=selected.loc[selected.queued]
        if len(q):
            times=q.local_s.to_numpy()
            k=np.searchsorted(local,times).clip(0,len(local)-1)
            p=(k-1).clip(0,len(local)-1)
            nearest=np.where(abs(times-local[p]-response)<abs(times-local[k]-response),p,k)
            delays=times-local[nearest]
            possible=pd.DataFrame({'k':nearest,'delay':delays},index=q.index)
            heads=possible.loc[possible.delay.between(-12,18)].sort_values('delay').drop_duplicates('k')
            result.loc[heads.index,'lead_error_s']=heads.delay-response
    result['right_turn']=result.movement.isin(ref['right_turns'])
    return result


def scores(events,green_error):
    nonright=events.loc[~events.right_turn]
    red=int(nonright.candidate_color.eq('red').sum())
    rt=events.loc[events.right_turn]
    lead=events.lead_error_s.dropna()
    tails=events.dropna(subset=['tail_to_green_end_s']).sort_values('local_s').drop_duplicates(
        ['movement','green_window_open_local_s'],keep='last').tail_to_green_end_s
    return dict(events=len(events),nonright_count=len(nonright),nonright_red=red,
                nonright_red_rate=red/len(nonright) if len(nonright) else None,
                nonright_green_or_yellow_rate=float(nonright.candidate_color.isin(['green','yellow']).mean())
                if len(nonright) else None,
                right_events=len(rt),right_red_candidates=int(rt.candidate_color.eq('red').sum()),
                green=int(events.candidate_color.eq('green').sum()),
                yellow=int(events.candidate_color.eq('yellow').sum()),
                green_or_yellow_rate=float(events.candidate_color.isin(['green','yellow']).mean()) if len(events) else None,
                queue_release_samples=len(lead),queue_release_mae_s=float(lead.abs().mean()) if len(lead) else None,
                queue_release_bias_s=float(lead.mean()) if len(lead) else None,
                last_crossing_before_green_end_median_s=float(tails.median()) if len(tails) else None,
                rsm_green_duration_mae_s=green_error)


def signal_matrix(green,yellow,ref,links,foes):
    state=np.full((N_TICKS,len(links)),'r',dtype='<U1')
    priority=[]
    for link in links:
        i,m=link['index'],link['movement']
        g,y=movement_state(green,yellow,ref['movement_phase'][m])
        state[y,i]='y'
        state[g,i]='g'
        if m not in ref['yielding_turns'] and m not in ref['right_turns']:
            priority.append(i)
    protection=[]
    for i in priority:
        g=state[:,i]=='g'
        if protection:
            prior=np.asarray(protection)
            conflicts=prior[foes[i,prior]]
            if len(conflicts):
                g&=~(state[:,conflicts]=='G').any(axis=1)
        state[g,i]='G'
        protection.append(i)
    return state


def protect_count(state,foes):
    g=(state=='G').astype(np.int64)
    return int(np.triu((g.T@g)*foes,1).sum())


def replay_xml(output,states,recordings):
    root=ET.Element('additional')
    for index,recording in enumerate(recordings,1):
        start=int(grid(civil(recording)+.1))
        total=1020 if index==1 else 900
        for j,state in states.items():
            snapshot=state[start:start+total*TICK]
            if len(snapshot)!=total*TICK:
                raise ValueError('The configured replay exceeds the observation window')
            changes=np.r_[True,(snapshot[1:]!=snapshot[:-1]).any(axis=1)]
            begin=np.flatnonzero(changes)
            end=np.r_[begin[1:],len(snapshot)]
            program=ET.SubElement(root,'tlLogic',id=j,type='static',programID=f'inferred_period_{index}',offset='0')
            for a,b in zip(begin,end):
                ET.SubElement(program,'phase',duration=f'{(b-a)/TICK:.1f}',state=''.join(snapshot[a]))
            # A SUMO static program wraps even when the review config stops at
            # the recording boundary. Make that unused wrap safe as well.
            tail=''.join('y' if lamp in 'Ggy' else 'r' for lamp in snapshot[-1])
            ET.SubElement(program,'phase',duration='4.0',state=tail)
            ET.SubElement(program,'phase',duration=f'{END_GUARD_S-4.0:.1f}',
                          state='r'*len(tail))
    save(root,output)


def run(network,mapping,output):
    output.mkdir(parents=True,exist_ok=True)
    cfg=json.loads(REFERENCE.read_text('utf-8'))
    rules=cfg['search']
    all_events,junctions,recordings=observed_events(network,mapping)
    all_events.to_csv(output/'observed_stopline_crossings.csv',index=False)
    states={}
    summary={}
    ranked=[]
    export_audit=[]
    export_windows=[]
    start,end,step=rules['additional_clock_shift_s']
    toler,response=rules['red_edge_tolerance_s'],rules['start_response_s']
    for j,ref in cfg['junctions'].items():
        training=all_events.loc[all_events.junction.eq(j)&all_events.recording.eq(recordings[0])]
        test=all_events.loc[all_events.junction.eq(j)&all_events.recording.eq(recordings[1])]
        rows=rsm_rows(ref['controller'])
        candidates=[]
        for offset,shift,order,place in itertools.product(range(start,end+1,step),rules['rsm_row_shift'],
                                                           ref['side_order'],rules['side_placement']):
            green,yellow,_,green_error=compile_timing(rows,ref,offset,shift,order,place)
            fit=scores(classify(training,green,yellow,ref,toler,response),green_error)
            lead=fit['queue_release_mae_s'] if fit['queue_release_mae_s'] is not None else 15.
            base=fit['nonright_red_rate'] if fit['nonright_red_rate'] is not None else 1.
            cost=rules['weights']['non_right_red']*base+rules['weights']['queued_release']*min(lead/15,1)+(
                rules['weights']['green_duration_error']*min(green_error/20,1))
            candidates.append(dict(junction=j,clock_adjustment_s=offset,row_shift=shift,side_order=order,
                                   side_placement=place,objective=cost,**fit))
        candidates.sort(key=lambda c:(c['objective'],abs(c['row_shift']),abs(c['clock_adjustment_s'])))
        for rank,row in enumerate(candidates,1):
            row['rank']=rank
        ranked.extend(candidates)
        best=candidates[0]
        green,yellow,windows,green_error=compile_timing(rows,ref,best['clock_adjustment_s'],best['row_shift'],
                                                       best['side_order'],best['side_placement'])
        state=signal_matrix(green,yellow,ref,*junctions[j])
        states[j]=state
        conflicts=protect_count(state,junctions[j][1])
        if conflicts:
            raise ValueError(f'{j} candidate has {conflicts} protected conflict ticks')
        holdout=classify(test,green,yellow,ref,toler,response)
        export_audit.append(classify(training,green,yellow,ref,toler,response).assign(window='fit'))
        export_audit.append(holdout.assign(window='later_recording'))
        export_windows.extend(dict(junction=j,**w) for w in windows)
        similar=[c['clock_adjustment_s'] for c in candidates if c['objective']<=best['objective']+.01]
        summary[j]=dict(controller=ref['controller'],clock_minus_trajectory_prior_s=ref['controller_minus_trajectory_clock_s'],
                        rsm_to_trajectory_s=best['clock_adjustment_s']-ref['controller_minus_trajectory_clock_s'],
                        candidate_count=len(candidates),best=best,protected_conflict_ticks=conflicts,
                        later_recording=scores(holdout,green_error),
                        near_best_additional_clock_range_s=[min(similar),max(similar)])
    pd.DataFrame(ranked).to_csv(output/'candidate_ranking.csv',index=False)
    pd.DataFrame(export_windows).to_csv(output/'inferred_phase_timeline.csv',index=False)
    pd.concat(export_audit).to_csv(output/'crossing_signal_audit.csv',index=False)
    for period in (1,2):
        # Keep only one program per TLS in each loadable additional file.
        root=output/f'period{period}.add.xml'
        if period==1:
            replay_xml(output/'inferred_programs.add.xml',states,recordings)
        replay=ET.parse(output/'inferred_programs.add.xml').getroot()
        for program in list(replay):
            if program.get('programID')!=f'inferred_period_{period}':
                replay.remove(program)
        save(replay,root)
    result=dict(evidence='RSM_constrained_trajectory_inference',verified_lamp_states=False,
                stopline_reference='current corridor network; some approaches use candidate lines',
                yellow_and_all_red='archived durations; boundaries inferred',
                network_sha256=hashlib.sha256(network.read_bytes()).hexdigest(),
                reference_sha256=hashlib.sha256(REFERENCE.read_bytes()).hexdigest(),
                recordings=list(map(int,recordings)),junctions=summary)
    (output/'signal_inference_summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--network',type=Path,default=BASE/'network/corridor.net.xml')
    parser.add_argument('--mapping',type=Path,default=BASE/'review/trajectory_mapping/mapped_trajectories.csv.gz')
    parser.add_argument('--output',type=Path,default=BASE/'review/signal_inference')
    args=parser.parse_args()
    run(args.network,args.mapping,args.output)
