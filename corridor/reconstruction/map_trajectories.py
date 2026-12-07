"""Map historical vehicle fronts to directed corridor lanes and audit continuity."""

import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from corridor.reconstruction.build_corridor import ROOT, points, raw_tracks


CELL_M = 10.
RADIUS_M = 8.
TOP_K = 6
MAX_OBSERVATION_GAP = 1.


def graph(net_path):
    root=ET.parse(net_path).getroot()
    lanes={}
    for edge in root.findall('edge'):
        for lane in edge.findall('lane'):
            lanes[lane.get('id')]=(edge.get('id'),points(lane.get('shape')),lane.attrib)
    ids={lane:i for i,lane in enumerate(lanes)}
    edges=np.array([item[0] for item in lanes.values()])
    sizes=[]
    segments=[]
    bins=defaultdict(set)
    for lane,(edge,xy,attrs) in lanes.items():
        lengths=np.linalg.norm(np.diff(xy,axis=0),axis=1)
        sizes.append(lengths.sum())
        station=0.
        for a,b,length in zip(xy,xy[1:],lengths):
            if length<=1e-6:
                continue
            direction=(b-a)/length
            idx=len(segments)
            segments.append([*a,*direction,length,station,ids[lane]])
            lo=np.floor((np.minimum(a,b)-RADIUS_M)/CELL_M).astype(int)
            hi=np.floor((np.maximum(a,b)+RADIUS_M)/CELL_M).astype(int)
            for i in range(lo[0],hi[0]+1):
                for j in range(lo[1],hi[1]+1):
                    bins[i,j].add(idx)
            station+=length
    n=len(ids)
    relation=np.zeros((n+1,n+1),dtype=np.int8)
    np.fill_diagonal(relation[:n,:n],1)
    for con in root.findall('connection'):
        src=ids[f"{con.get('from')}_{con.get('fromLane')}"]
        dest=ids[con.get('via') or f"{con.get('to')}_{con.get('toLane')}"]
        relation[src,dest]=2
    for lane,(edge,_,attrs) in lanes.items():
        for delta,attribute in [(-1,'changeRight'),(1,'changeLeft')]:
            target=ids.get(f"{edge}_{int(attrs['index'])+delta}")
            if target is not None:
                if edge.startswith(':'):
                    # Observed lateral motion across parallel lanes of one
                    # movement is reportable, without implying SUMO allows it.
                    relation[ids[lane],target]=5
                elif {'passenger','all'}.intersection(attrs.get(attribute,'all').split()):
                    relation[ids[lane],target]=3
    # Short junction lanes can be crossed between successive observations.
    direct=relation==2
    two=(direct.astype(np.int16)@direct.astype(np.int16))>0
    three=(two.astype(np.int16)@direct.astype(np.int16))>0
    relation[(two|three)&(relation==0)]=4
    return list(ids),edges,np.array(sizes),np.array(segments),bins,relation


def candidates(xy,heading,speed,segments,bins,n_lanes):
    lane=np.full((len(xy),TOP_K),n_lanes,dtype=np.int16)
    station=np.zeros_like(lane,dtype=np.float32)
    distance=np.full_like(station,np.inf)
    cosine=np.zeros_like(station)
    cost=np.full_like(station,60.)
    cost[:,0]=24.
    cells=np.floor(xy/CELL_M).astype(int)
    keys, rev=np.unique(cells,axis=0,return_inverse=True)
    sort=np.argsort(rev,kind='stable')
    breaks=np.r_[0,np.cumsum(np.bincount(rev))]
    for cell_index,key in enumerate(keys):
        candidates_here=bins.get(tuple(key))
        if not candidates_here:
            continue
        data=segments[sorted(candidates_here)]
        raw_lanes=data[:,6].astype(int)
        unique_lanes,first=np.unique(raw_lanes,return_index=True)
        for start in range(breaks[cell_index],breaks[cell_index+1],8000):
            idx=sort[start:min(start+8000,breaks[cell_index+1])]
            displacement=xy[idx,None,:]-data[None,:,:2]
            along=(displacement*data[None,:,2:4]).sum(axis=2).clip(0,data[:,4])
            residual=np.linalg.norm(displacement-along[:,:,None]*data[None,:,2:4],axis=2)
            align=heading[idx]@data[:,2:4].T
            heading_weight=np.clip(speed[idx]/3,0,1)[:,None]
            emission=residual**2+8*heading_weight*(1-align)
            by_lane=np.minimum.reduceat(emission,first,axis=1)
            k=min(TOP_K-1,len(first))
            best=np.argsort(by_lane,axis=1)[:,:k]
            result=first[best].copy()
            row=np.arange(len(idx))[:,None]
            stop=np.r_[first[1:],len(data)]
            for shift in range(1,int(np.max(stop-first))):
                alternate=np.minimum(first[best]+shift,stop[best]-1)
                improves=emission[row,alternate]<emission[row,result]
                result=np.where(improves,alternate,result)
            close=residual[row,result]<=RADIUS_M
            lane[idx,1:k+1]=np.where(close,unique_lanes[best],n_lanes)
            station[idx,1:k+1]=data[result,5]+along[row,result]
            distance[idx,1:k+1]=residual[row,result]
            cosine[idx,1:k+1]=align[row,result]
            cost[idx,1:k+1]=np.where(close,emission[row,result],60.)
    return lane,station,distance,cosine,cost


def match(data,net_path):
    ids,edges,lengths,segments,bins,relation=graph(net_path)
    n=len(ids)
    xy=data[['x','y']].to_numpy()
    rec=data.recording.to_numpy()
    vid=data.vehicle_id.to_numpy()
    frames=data.frame_id.to_numpy()
    dt=np.diff(data.global_time.to_numpy(),prepend=0)/1000
    starts=np.r_[True,(vid[1:]!=vid[:-1])|(rec[1:]!=rec[:-1])]|(dt>MAX_OBSERVATION_GAP)|(dt<=0)
    begin=np.flatnonzero(starts)
    end=np.r_[begin[1:],len(data)]
    index=np.arange(len(data))
    a=np.maximum(index-3,np.repeat(begin,end-begin))
    b=np.minimum(index+3,np.repeat(end-1,end-begin))
    travel=xy[b]-xy[a]
    norm=np.linalg.norm(travel,axis=1)
    heading=travel/np.maximum(norm[:,None],1e-6)
    speed=np.minimum(data.v_vel.to_numpy()*.3048,norm/np.maximum(.1,(frames[b]-frames[a])*.1))
    lane,s,d,cos,emission=candidates(xy,heading,speed,segments,bins,n)
    trace=np.zeros((len(data),TOP_K),dtype=np.uint8)
    score=emission.copy()
    link_lengths=np.r_[lengths,0.]
    for step in range(1,int((end-begin).max())):
        i=begin+step
        i=i[i<end]
        p=i-1
        old=lane[p,:,None]
        new=lane[i,None,:]
        rel=relation[old,new]
        advance=s[i,None,:]-s[p,:,None]
        physical=np.linalg.norm(xy[i]-xy[p],axis=1)[:,None,None]
        same=np.maximum(0,-advance-.75)*3+np.maximum(0,advance-physical-1.5)*2
        link=s[i,None,:]+link_lengths[old]-s[p,:,None]
        enter=np.maximum(0,link-physical-1.8)*2
        penalty=np.select([rel==1,rel==2,rel==3,rel==4,rel==5],
                          [same,.25+enter,2.5+.3*np.abs(advance),1.5+enter,4+.5*np.abs(advance)],default=15.)
        penalty=np.where((old==n)|(new==n),np.where(old==new,0.,6.),penalty)
        alt=score[p,:,None]+penalty
        trace[i]=np.argmin(alt,axis=1)
        score[i]+=alt.min(axis=1)
    chosen=np.zeros(len(data),dtype=np.uint8)
    chosen[end-1]=np.argmin(score[end-1],axis=1)
    for step in range(1,int((end-begin).max())):
        i=end-1-step
        i=i[i>=begin]
        chosen[i]=trace[i+1,chosen[i+1]]
    selected=lane[index,chosen]
    dist=d[index,chosen]
    align=cos[index,chosen]
    state=relation[np.r_[n,selected[:-1]],selected]
    discontinuity=(~starts)&(selected<n)&(np.r_[n,selected[:-1]]<n)&(state==0)
    distinct=np.where((lane!=selected[:,None])&(lane<n),emission,np.inf).min(axis=1)
    close_alternative=(distinct-emission[index,chosen])<1
    result=data[['recording','vehicle_id','frame_id','global_time','x','y','direction','lane_id','section_id','int_id']].copy()
    result['sumo_lane']=np.array([*ids,''])[selected]
    result['sumo_edge']=np.append(edges,'')[selected]
    result['s_m']=np.where(selected<n,s[index,chosen],np.nan)
    result['distance_m']=np.where(selected<n,dist,np.nan)
    result['status']=np.select([selected==n,(speed>2)&(align<0),dist>1.75,close_alternative],
                               ['unmapped','opposed_heading','offset_gt_1_75','ambiguous'],default='matched')
    result['transition']=np.array([
        'disconnected','same_lane','connected','lane_change','short_link_chain','observed_internal_lateral',
    ])[state]
    result.loc[starts,'transition']='track_start'
    result.loc[(~starts)&((selected==n)|(np.r_[n,selected[:-1]]==n)),'transition']='unmapped_neighbor'
    result['discontinuity']=discontinuity
    return result


def export(result,net_path,output,detail):
    output.mkdir(parents=True,exist_ok=True)
    frames=len(result)
    groups=result.groupby(['recording','section_id','int_id','direction'],dropna=False)
    regional=groups.agg(frames=('status','size'),mapped=('distance_m','count'),
                        p95_m=('distance_m',lambda x:x.quantile(.95)),
                        discontinuities=('discontinuity','sum')).reset_index()
    regional.to_csv(output/'mapping_by_region.csv',index=False,float_format='%.4f')
    physical=result.distance_m.notna()
    issue=(result.status.isin(['unmapped','opposed_heading','offset_gt_1_75'])|result.discontinuity)
    problems=result.loc[issue].copy()
    problems.to_csv(output/'mapping_flags.csv.gz',index=False,float_format='%.4f')
    if detail:
        result.to_csv(output/'mapped_trajectories.csv.gz',index=False,float_format='%.4f')
    metadata={
        'net_sha256':hashlib.sha256(net_path.read_bytes()).hexdigest(),
        'frames':frames,'mapped_frames':int(physical.sum()),'mapping_rate':float(physical.mean()),
        'vehicles':len(result[['recording','vehicle_id']].drop_duplicates()),
        'p50_m':float(result.distance_m.median()),'p95_m':float(result.distance_m.quantile(.95)),
        'distance_gt_1_75':int(result.distance_m.gt(1.75).sum()),
        'status_counts':result.status.value_counts().to_dict(),
        'transition_counts':result.transition.value_counts().to_dict(),
        'discontinuities':int(result.discontinuity.sum()),
    }
    (output/'trajectory_mapping.json').write_text(json.dumps(metadata,indent=2),encoding='utf-8')


def main():
    directory=ROOT/'corridor'
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--network',type=Path,default=directory/'network/corridor.net.xml')
    parser.add_argument('--output',type=Path,default=directory/'review/trajectory_mapping')
    parser.add_argument('--summary-only',action='store_true')
    args=parser.parse_args()
    data=raw_tracks().sort_values(['recording','vehicle_id','frame_id']).reset_index(drop=True)
    export(match(data,args.network),args.network,args.output,not args.summary_only)


if __name__=='__main__':
    main()
