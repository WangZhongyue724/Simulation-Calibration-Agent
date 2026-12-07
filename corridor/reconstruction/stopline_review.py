"""Apply registered historical markings and summarize independent field evidence."""

import argparse
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from corridor.reconstruction.build_corridor import ROOT, points, raw_tracks, save, update_shape

CORRIDOR = ROOT/'corridor'
EVIDENCE = CORRIDOR/'sources/stopline_evidence'
REFERENCES = EVIDENCE/'marking_references.json'
CONTROLLERS = dict(J1=87,J2=88,J3=89,J4=90)
# Controller clock minus trajectory clock, estimated in the published NGSIM study.
CLOCK_OFFSET_S = dict(J1=-3,J2=28,J3=17,J4=30)
PHASE_ROW = re.compile(r'^(\d{2}):(\d{2}):(\d{2})\s+(\d+)\s+(\d+)\s+(\d+)\s')


def load_rules():
    return json.loads(REFERENCES.read_text('utf-8'))['approaches']


def normal(line,direction):
    tangent=line[1]-line[0]
    n=np.array([-tangent[1],tangent[0]])/np.linalg.norm(tangent)
    return n if n@direction>0 else -n


def amend(network,rules):
    root=ET.parse(network).getroot()
    all_lanes={l.get('id'):l for l in root.findall('edge/lane')}
    audit={}
    for name,ref in rules.items():
        edge=ref['edge']
        line=np.array(ref['line'])
        members=root.findall(f"./edge[@id='{edge}']/lane")
        discrepancies={}
        moved=False
        for lane in members:
            link_shape=points(lane.get('shape'))
            start=link_shape[-1]
            u=start-link_shape[-2]
            u=u/np.linalg.norm(u)
            n=normal(line,u)
            offset=float((start-line[0])@n)
            delta=-offset/float(u@n)
            end=start
            if ref['action']=='align' and abs(offset)>.25:
                if abs(delta)>ref.get('max_shift_m',5.) or delta < -np.linalg.norm(start-link_shape[-2]):
                    raise ValueError(f'Unsafe marking projection on {lane.get("id")}: {delta:.3f}')
                end=start+u*delta
                update_shape(lane,np.vstack([link_shape[:-1],end]))
                links=root.findall(f"./connection[@from='{edge}'][@fromLane='{lane.get('index')}']")
                for link in links:
                    via=all_lanes[link.get('via')]
                    curve=points(via.get('shape'))
                    arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(curve,axis=0),axis=1))]
                    if delta>0:
                        # Remove the portion that is now part of the incoming lane.
                        usable=(curve-end)@u>.25
                        usable[-1]=True
                        tail=curve[1:][usable[1:]]
                        if len(tail)==1 and (tail[-1]-end)@u<.25:
                            raise ValueError(f'New endpoint consumes {via.get("id")}')
                        new=np.vstack([end,tail])
                    else:
                        advance=max(1.,min(8.,arc[-1]))
                        weight=np.maximum(0,1-arc/advance)**2
                        new=curve+(end-start)*weight[:,None]
                        new[0]=end
                        new[-1]=curve[-1]
                    update_shape(via,new)
                moved=True
            discrepancies[lane.get('id')]={'before_m':round(offset,3),
                                           'after_m':round(float((end-line[0])@n),3),
                                           'move_along_lane_m':round(delta,3) if end is not start else 0.}
        if moved:
            shared=np.mean([np.linalg.norm(np.diff(points(l.get('shape')),axis=0),axis=1).sum()
                            for l in members])
            for lane in members:
                lane.set('length',f'{shared:.2f}')
        audit[name]={'reference_evidence':ref['evidence'],'geometry_changed':moved,'lanes':discrepancies,
                     'max_after_m':max(abs(x['after_m']) for x in discrepancies.values()),
                     'history_geometry_status': 'review_required' if ref['action']=='review' else 'within_reference',
                     'verified_red_windows':0,'red_head_status':'pending_unverified_red_lamp_timestamps'}
    save(root,network)
    return audit


def cycle_clock(controller):
    events=[]
    for line in (EVIDENCE/f'RSM{controller:03d}-061605.txt').read_text(errors='replace').splitlines():
        match=PHASE_ROW.match(line)
        if match:
            h,m,s,plan,cycle,offset=map(int,match.groups())
            if 8*3600+26*60 <= h*3600+m*60+s <= 9*3600+4*60:
                events.append(h*3600+m*60+s)
    return np.array(sorted(set(events)))


def dwell_heads(mapping_path,network,rules):
    """Stopped fronts grouped by RSM clock interval for screening only."""
    v=raw_tracks()[['recording','vehicle_id','frame_id','v_vel']]
    obs=pd.read_csv(mapping_path,usecols=['recording','vehicle_id','frame_id','global_time','x','y',
                                         'sumo_lane','distance_m'])
    obs=obs.merge(v,on=['recording','vehicle_id','frame_id'],validate='one_to_one')
    root=ET.parse(network).getroot()
    summaries=[]
    selected=[]
    for key,ref in rules.items():
        edge=ref['edge']
        ticks=cycle_clock(CONTROLLERS[key[:2]])
        clock_offset=CLOCK_OFFSET_S[key[:2]]
        line=np.asarray(ref['line'])
        methods={c.get('via'):edge+'_'+c.get('fromLane')
                 for c in root.findall(f"./connection[@from='{edge}']") if c.get('via')}
        for lane in root.findall(f"./edge[@id='{edge}']/lane"):
            lid=lane.get('id')
            possible={lid,*[via for via,source in methods.items() if source==lid]}
            shape=points(lane.get('shape'))
            u=shape[-1]-shape[-2]
            u=u/np.linalg.norm(u)
            n=normal(line,u)
            samples=obs.loc[obs.sumo_lane.isin(possible)&obs.distance_m.le(2.5)].copy()
            samples['signed_gap_m']=-((samples[['x','y']].to_numpy()-line[0])@n)/(n@u)
            near=samples.loc[samples.signed_gap_m.between(-5,16)].sort_values(
                ['recording','global_time','signed_gap_m','vehicle_id'])
            heads=near.drop_duplicates(['recording','global_time']).copy()
            running=~heads.v_vel.mul(.3048).le(.5)
            breaks=(heads.global_time.diff().ne(100)|heads.recording.ne(heads.recording.shift())|
                    heads.vehicle_id.ne(heads.vehicle_id.shift())|running|running.shift(fill_value=True))
            for _,episode in heads.loc[~running].groupby(breaks.cumsum()):
                if len(episode)<10:
                    continue
                final=episode.iloc[-1]
                # NGSIM UTC timestamps displayed in local PDT on the survey date.
                local=(final.global_time/1000-7*3600)%86400
                interval=np.searchsorted(ticks,local+clock_offset,side='right')-1
                if interval<0 or interval+1>=len(ticks):
                    continue
                selected.append({'approach':key,'lane':lid,'recording':int(final.recording),
                                 'controller_clock_anchor_s':int(ticks[interval]),
                                 'estimated_controller_clock_offset_s':clock_offset,
                                 'vehicle_id':int(final.vehicle_id),'last_frame_id':int(final.frame_id),
                                 'global_time':int(final.global_time),'dwell_s':len(episode)*.1,
                                 'signed_gap_m':float(episode.tail(5).signed_gap_m.median()),
                                 'lamp_state_evidence':'unverified'})
            summaries.append({'approach':key,'lane':lid,'official_cycle_intervals':max(len(ticks)-1,0)})
    rows=pd.DataFrame(selected)
    if len(rows):
        rows=rows.sort_values('global_time').drop_duplicates(['approach','lane','recording','controller_clock_anchor_s'],
                                                             keep='last')
    for summary in summaries:
        values=rows.loc[rows.approach.eq(summary['approach'])&rows.lane.eq(summary['lane']),'signed_gap_m']
        summary.update(diagnostic_intervals=len(values),verified_red_intervals=0,
                       diagnostic_median_signed_m=float(values.median()) if len(values) else None,
                       diagnostic_median_absolute_m=float(values.abs().median()) if len(values) else None,
                       diagnostic_p90_absolute_m=float(values.abs().quantile(.9)) if len(values) else None,
                       verdict='pending_unverified_red_lamp_timestamps')
    return rows,pd.DataFrame(summaries)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--net',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--mapping',type=Path)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    if args.mapping:
        episodes,summary=dwell_heads(args.mapping,args.net,load_rules())
        episodes.to_csv(args.output/'cycle_head_proxy.csv',index=False)
        summary.to_csv(args.output/'per_lane_head_review.csv',index=False)
    else:
        audit=amend(args.net,load_rules())
        (args.output/'stopline_geometry.json').write_text(json.dumps(audit,indent=2),encoding='utf-8')


if __name__=='__main__':
    main()
