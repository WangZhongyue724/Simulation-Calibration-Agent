"""Audit and plot the four-junction geometry without changing the J2 protocol."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
import numpy as np

from src.calibration.evaluation.network_metrics import Network, project
from corridor.reconstruction.build_corridor import (
    J2_GEOMETRY_REVISIONS, REFERENCE, TOOLS, j2_east_reference_x, points, raw_tracks, save,
)


THROUGH = {
    'NB': 'J1_S_in C12_NB S_up S_in J2_N_out N_out C23_NB J3_S_in C34_NB_S C34_NB_M J4_S_in J4_N_out'.split(),
    'SB': 'J4_N_feeder J4_N_in C43_SB_N C43_SB_M J3_N_in N_top C23_SB_TAPER N_left_entry N_mid N_in J2_S_out C21_SB J1_S_out'.split(),
}
PORTS = {
    'J2': {a:[a+'_in','J2_'+a+'_out'] for a in 'NSEW'},
}
EXPECTED = {
    'J1': {'S':2,'N':3,'E':3},
    'J2': {'S':5,'N':6,'E':3,'W':3},
    'J3': {'S':5,'N':5,'E':2,'W':2},
    'J4': {'S':5,'N':5,'E':3,'W':2},
}
PORT_PAIRS = {
    'J1': ('SN','NS','EN','ES'),
    'J3': ('SN','SW','SE','NS','NE','NW','WE','WN','WS','EW','ES','EN'),
    'J4': ('SN','SW','SE','NS','NE','NW','WE','WN','WS','EW','EN','ES'),
}
SECTIONS = {
    1: ('J1_S_in','J1_S_out'),
    2: (['C12_NB','S_up','S_in'],['J2_S_out','C21_SB']),
    3: (['J2_N_out','N_out','C23_NB','J3_S_in'],['N_top','C23_SB_TAPER','N_left_entry','N_mid','N_in']),
    4: (['C34_NB_S','C34_NB_M','J4_S_in'],['C43_SB_N','C43_SB_M','J3_N_in']),
    5: ('J4_N_out',['J4_N_feeder','J4_N_in']),
}
SPACING = {
    'J1-J2': (THROUGH['NB'][1:4],THROUGH['SB'][-3:-1]),
    'J2-J3': (THROUGH['NB'][4:8],THROUGH['SB'][5:10]),
    'J3-J4': (THROUGH['NB'][8:11],THROUGH['SB'][2:5]),
}
BAYS = {
    'J3_NB_left':('J3_S_in',4),
    'J3_NB_shared_right':('J3_S_in',0),
    'J3_SB_left':('J3_N_in',4),
    'J4_NB_left':('J4_S_in',4),
    'J4_SB_left':('J4_N_in',4),
}
LIMITS = {'J1':(-14,33,-7,42),'J2':(-33,30,96,158),
          'J3':(-48,16,300,355),'J4':(-99,-22,426,493)}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_json(path, data):
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')


def lane_shapes(net, edges):
    return [net.lanes[lane][1] for edge in edges for lane in net.edges[edge].values()]


def j2_image_check(root):
    prior=ET.parse(REFERENCE).getroot()
    old={lane.get('id'):points(lane.get('shape'))[-1]
         for lane in prior.findall("./edge[@id='E_in']/lane")}
    east=[]
    for lane in root.findall("./edge[@id='E_in']/lane"):
        key=lane.get('id')
        x,y=points(lane.get('shape'))[-1]
        historic=j2_east_reference_x(y)
        east.append({'lane':key,'old_x_m':old[key][0],'current_x_m':x,
                     'reference_x_m':round(historic,3),'old_offset_m':round(old[key][0]-historic,3),
                     'current_offset_m':round(x-historic,3)})
    groups=[]
    for edges,prefixes in [
            ({'N_out','C23_NB','J3_S_in'},(':C23_BAY_',)),
            ({'N_top','C23_SB_TAPER','N_left_entry'},(':N_LEFT_ENTRY_',':C23_SB_SPLIT_'))]:
        shapes=[points(lane.get('shape')) for edge in root.findall('edge')
                if edge.get('id') in edges or edge.get('id').startswith(prefixes)
                for lane in edge.findall('lane')]
        grid=np.arange(245.,294.01,.1)
        distances=[]
        for shape in shapes:
            shape=shape[np.argsort(shape[:,1])]
            distances.append(np.interp(grid,shape[:,1],shape[:,0],left=np.nan,right=np.nan))
        groups.append(np.stack(distances))
    separation=np.nanmin(groups[0],axis=0)-np.nanmax(groups[1],axis=0)
    return {'east_crosswalk_reference':east,'evidence_source':'digitized_historical_crosswalk_edge_proxy',
            'north_corridor_fanout_lane_counts':[3,4,5],
            'opposing_centerline_min_separation_m':round(float(np.nanmin(separation)),3),
            'opposing_separation_local_y_range_m':[245,294]}


def closest(query, shapes):
    result=np.full(len(query),np.inf)
    for shape in shapes:
        result=np.minimum(result,project(query,shape)[1])
    return result


def lane_path(net, route, lateral=True):
    reached={lane for lane in net.edges[route[0]].values() if net.permits(lane,'passenger')}
    for start,end in zip(route,route[1:]):
        if lateral:
            reached=net.lateral(reached,start,'passenger')
        reached={dst for src,dst,via in net.links[start,end]
                 if src in reached and all(net.permits(lane,'passenger')
                                          for lane in [*net.chain(via,dst),dst])}
    return bool(reached)


def retained_j2(root):
    previous=ET.parse(REFERENCE).getroot()
    preserved={}
    for tag in ('edge','junction','tlLogic'):
        by_id={n.get('id'):n for n in root.findall(tag)}
        nodes=[n for n in previous.findall(tag)
               if n.get('id') not in {'S','N','N_UPSTREAM','N_LEFT_ENTRY',':N_LEFT_ENTRY_0'}]
        matches=0
        revisions=[]
        for old in nodes:
            new=by_id[old.get('id')]
            geometry_only=old.get('id') in J2_GEOMETRY_REVISIONS.get(tag,set())
            def compare(node,edge_attributes):
                return {k:v for k,v in node.attrib.items()
                        if k not in edge_attributes and not (geometry_only and k in {'shape','length'})}
            matching=(compare(old,{'from','to'})==compare(new,{'from','to'}) and
                      [compare(c,set()) for c in old]==[compare(c,set()) for c in new])
            matches+=matching
            if geometry_only:
                revisions.append(old.get('id'))
        preserved[tag]={'matching':matches,'total':len(nodes),'geometry_revisions':sorted(revisions)}
    old_links=[c.attrib for c in previous.findall('connection')
               if c.get('from')!='N_top' and not c.get('from').startswith(':N_LEFT_ENTRY_')]
    lookup={tuple(sorted(c.attrib.items())) for c in root.findall('connection')}
    preserved['connection']={'matching':sum(tuple(sorted(c.items())) in lookup for c in old_links),
                             'total':len(old_links)}
    first=[c for c in root.findall("connection[@from='N_top'][@to='C23_SB_TAPER']")]
    second=[c for c in root.findall("connection[@from='C23_SB_TAPER'][@to='N_left_entry']")]
    pairs={(a.get('fromLane'),b.get('toLane')) for a in first for b in second if a.get('toLane')==b.get('fromLane')}
    expected={(c.get('fromLane'),c.get('toLane'))
              for c in previous.findall("connection[@from='N_top'][@to='N_left_entry']")}
    preserved['split_connections']={'matching':len(pairs&expected),'total':len(expected),
                                    'extra_pairs':sorted(pairs-expected)}
    return preserved


def links_and_seams(net,root,ports):
    counts={}
    for j,approaches in EXPECTED.items():
        counts[j]={a:{'reference':n,'model':len(net.edges[ports[j][a][0]])} for a,n in approaches.items()}
    movements={}
    for j,pairs in PORT_PAIRS.items():
        movements[j]={pair:lane_path(net,[ports[j][pair[0]][0],ports[j][pair[1]][1]],False)
                      for pair in pairs}
    movements['J2']={f'{a}{b}':lane_path(net,[incoming,ports['J2'][b][1]],False)
                     for a,(incoming,_) in ports['J2'].items() for b in ports['J2']
                     if (incoming,ports['J2'][b][1]) in net.links}
    geometry=[]
    for (start,end),links in net.links.items():
        if start in net.internal or end in net.internal:
            continue
        for src,dst,via in links:
            chain=[src,*net.chain(via,dst),dst]
            gaps=[float(np.linalg.norm(net.lanes[a][1][-1]-net.lanes[b][1][0]))
                  for a,b in zip(chain,chain[1:])]
            geometry.append({'from':src,'to':dst,'via':via,'max_join_gap_m':round(max(gaps),3)})
    external=[e for e in root.findall('edge') if e.get('function')!='internal']
    closed_ends={j.get('id') for j in root.findall('junction') if j.get('type')=='dead_end'}
    from_nodes={e.get('from') for e in external}-closed_ends
    to_nodes={e.get('to') for e in external}-closed_ends
    incoming={dst for src,dst,link in net.connections if link['from'] not in net.internal}
    outgoing={src for src,dst,link in net.connections if link['from'] not in net.internal}
    declared={l for e in external if e.get('id') in net.edges for l in net.edges[e.get('id')].values()}
    dead=[l for l in sorted(declared) if l not in outgoing
          and next(e for e in external if e.get('id')==net.lanes[l][0]).get('to') in from_nodes]
    isolated=[l for l in sorted(declared) if l not in incoming
              and next(e for e in external if e.get('id')==net.lanes[l][0]).get('from') in to_nodes]
    return counts,movements,sorted(geometry,key=lambda r:r['max_join_gap_m'],reverse=True),dead,isolated


def residuals(net,data):
    results=[]
    for segment,pair in SECTIONS.items():
        for direction,edges in zip((2,4),pair):
            if isinstance(edges,str):
                edges=[edges]
            shapes=lane_shapes(net,edges)
            for start,end in zip(edges,edges[1:]):
                for _,dst,via in net.links[start,end]:
                    shapes.extend(net.lanes[lane][1] for lane in net.chain(via,dst))
            limit=np.vstack(shapes)
            subset=data.loc[(data.section_id==segment)&(data.direction==direction)&
                            (data.lane_id.between(1,4)) & data.y.between(limit[:,1].min()+2,limit[:,1].max()-2)]
            dist=closest(subset[['x','y']].to_numpy(),shapes)
            if len(dist):
                results.append(dict(section=segment,direction='NB' if direction==2 else 'SB',
                                    frames=len(dist),vehicles=len(subset[['recording','vehicle_id']].drop_duplicates()),
                                    mae_m=round(float(dist.mean()),3),p50_m=round(float(np.median(dist)),3),
                                    p95_m=round(float(np.quantile(dist,.95)),3),
                                    exceed_1_75_rate=round(float((dist>1.75).mean()),5)))
    return results


def observed_crossings(net, data, ports, movements):
    """Audit complete crossings using contiguous observations and heading."""
    ordered=data.sort_values(['vehicle_id','frame_id']).copy()
    # A stationary front can flicker across the field annotation at a stop bar.
    # Stitch short zero-label gaps bounded by the same junction and small motion.
    by_vehicle=ordered.groupby('vehicle_id',sort=False)
    original_int=ordered.int_id.copy()
    for width in range(1,6):
        previous=by_vehicle.int_id.shift()
        renewed=by_vehicle.int_id.shift(-width)
        span=by_vehicle.frame_id.shift(-width)-by_vehicle.frame_id.shift()
        dx=by_vehicle.x.shift(-width)-by_vehicle.x.shift()
        dy=by_vehicle.y.shift(-width)-by_vehicle.y.shift()
        zero_run=ordered.int_id.eq(0)
        for offset in range(1,width):
            zero_run &= by_vehicle.int_id.shift(-offset).eq(0)
        repair=zero_run&previous.gt(0)&previous.eq(renewed)&span.eq(width+1)&((dx*dx+dy*dy)<.36)
        for offset in range(width):
            target=np.flatnonzero(repair)+offset
            ordered.iloc[target,ordered.columns.get_loc('int_id')]=previous.loc[repair].to_numpy()
    repaired_labels=int((original_int!=ordered.int_id).sum())
    vehicles=ordered.groupby('vehicle_id',sort=False)
    ordered['prev_frame']=vehicles.frame_id.shift()
    ordered['next_frame']=vehicles.frame_id.shift(-1)
    for axis in ('x','y','int_id'):
        ordered['prev_'+axis]=vehicles[axis].shift()
        ordered['next_'+axis]=vehicles[axis].shift(-1)
    new_visit = (ordered.prev_int_id.ne(ordered.int_id) |
                 ordered.prev_frame.ne(ordered.frame_id-1))
    ordered['visit']=new_visit.cumsum()
    counts={}
    for name,arms in ports.items():
        j=int(name[1:])
        frames=ordered.loc[ordered.int_id.eq(j)]
        ids=set(frames.vehicle_id)
        first=(frames.loc[frames.prev_int_id.eq(0) & frames.prev_frame.eq(frames.frame_id-1)]
               .set_index('visit'))
        last=(frames.loc[frames.next_int_id.eq(0) & frames.next_frame.eq(frames.frame_id+1)]
              .set_index('visit'))
        crossings=first.index.intersection(last.index)
        if len(crossings):
            crossings=crossings[first.loc[crossings,'frame_id'].to_numpy()<=last.loc[crossings,'frame_id'].to_numpy()]

        def match(rows, entering):
            position=rows[['prev_x','prev_y'] if entering else ['next_x','next_y']].to_numpy()
            inner=rows[['x','y']].to_numpy()
            motion=inner-position if entering else position-inner
            best=np.full(len(rows),np.inf)
            match=np.full(len(rows),'',dtype='U1')
            for arm,pair in arms.items():
                edge=pair[0 if entering else 1]
                if edge is None:
                    continue
                for shape in lane_shapes(net,[edge]):
                    tip=shape[-1] if entering else shape[0]
                    direction=(shape[-1]-shape[-2]) if entering else (shape[1]-shape[0])
                    dot=(motion*direction).sum(axis=1)
                    cosine=dot/np.maximum(1e-9,np.linalg.norm(motion,axis=1)*np.linalg.norm(direction))
                    error=np.linalg.norm(position-tip,axis=1)
                    score=error+2*(1-cosine)
                    improves=(error<=6)&(cosine>=.40)&(score<best)
                    best[improves]=score[improves]
                    match[improves]=arm
            return match

        incoming=match(first.loc[crossings],True)
        outgoing=match(last.loc[crossings],False)
        classified=[(int(vid),a+b) for vid,a,b in zip(first.loc[crossings,'vehicle_id'],incoming,outgoing)
                    if a and b]
        pairs=[pair for _,pair in classified]
        tally={p:pairs.count(p) for p in sorted(set(pairs))}
        uncovered={p:n for p,n in tally.items() if not movements[name].get(p)}
        counts[name]={'vehicles_seen_inside':len(ids),'recorded_complete_crossings':len(crossings),
                      'classified_crossings':len(pairs),'counts_by_pair':tally,
                      'uncovered_pairs':uncovered,
                      'uncovered_cases':[{'vehicle_id':vid,'pair':pair} for vid,pair in classified if pair in uncovered],
                      'covered_classified_crossings':len(pairs)-sum(uncovered.values()),
                      'evidence_source':'second_recording_contiguous_frames_and_heading'}
    for value in counts.values():
        value['stopped_boundary_labels_repaired_in_recording']=repaired_labels
    return counts


def section_boundary_proxy(net, data, ports):
    """Report annotation boundary offsets independently of historical stop bars."""
    ordered=data.sort_values(['vehicle_id','frame_id']).copy()
    grouped=ordered.groupby('vehicle_id',sort=False)
    ordered['next_j']=grouped.int_id.shift(-1)
    ordered['next_frame']=grouped.frame_id.shift(-1)
    lanes={'J1':{'S':(2,[2,1]),'N':(4,[3,2,1])},
           'J3':{'S':(2,[31,3,2,1,11]),'N':(4,[4,3,2,1,11])},
           'J4':{'S':(2,[4,3,2,1,11]),'N':(4,[4,3,2,1,11])}}
    audit={}
    for j,arms in lanes.items():
        audit[j]={}
        for arm,(direction,codes) in arms.items():
            section=int(j[1:])+(arm=='N')
            starts=ordered.loc[ordered.int_id.eq(0)&ordered.next_j.eq(int(j[1:]))&
                               ordered.section_id.eq(section)&
                               ordered.direction.eq(direction)&ordered.next_frame.eq(ordered.frame_id+1)]
            rows=[]
            for code,shape in zip(codes,lane_shapes(net,[ports[j][arm][0]])):
                samples=starts.loc[starts.lane_id.eq(code),['x','y']].to_numpy()
                vector=shape[-1]-shape[-2]
                offsets=(samples-shape[-1])@(vector/np.linalg.norm(vector))
                rows.append({'observed_lane':code,'samples':len(samples),
                             'median_signed_offset_m':round(float(np.median(offsets)),3) if len(samples)>=5 else None})
            audit[j][arm]=rows
    return {'evidence_source':'trajectory_area_boundary_proxy','historical_validation':False,'approaches':audit}


def pavement_spacing(net):
    result={}
    for pair,groups in SPACING.items():
        values={}
        for direction,route in zip(('NB','SB'),groups):
            reachable={}
            for lane in net.edges[route[0]].values():
                reachable[lane]=(float(net.lanes[lane][2]['length']),[lane])
            for start,end in zip(route,route[1:]):
                arrivals={}
                for src,dst,via in net.links[start,end]:
                    if src not in reachable:
                        continue
                    length,path=reachable[src]
                    hops=[*net.chain(via,dst),dst]
                    value=length+sum(float(net.lanes[lane][2]['length']) for lane in hops)
                    if dst not in arrivals or value<arrivals[dst][0]:
                        arrivals[dst]=(value,[*path,*hops])
                reachable=arrivals
            values[direction]=round(min(v[0] for v in reachable.values()),2) if reachable else None
        result[pair]={**values,'historical_reference_m':None,'status':'unverified_missing_reference'}
    return result


def turn_bays(net):
    results={}
    for name,(edge,index) in BAYS.items():
        lane=net.edges[edge][index]
        results[name]={'lane_id':lane,'sim_lane_length_m':float(net.lanes[lane][2]['length']),
                       'historical_effective_storage_m':None,'length_error_m':None,
                       'status':'unverified_missing_reference'}
    return results


def smoke(folder,net_path,ports,movements,tools,geometry_only):
    folder.mkdir(exist_ok=True)
    routes={}
    for direction,edges in THROUGH.items():
        routes[f'full_{direction}']=edges
    for j,rows in movements.items():
        for pair,valid in rows.items():
            if valid:
                routes[j+'_'+pair]=[ports[j][pair[0]][0],ports[j][pair[1]][1]]
    trial=ET.Element('routes')
    for i,(name,edges) in enumerate(routes.items()):
        ET.SubElement(trial,'route',id=name,edges=' '.join(edges))
        ET.SubElement(trial,'vehicle',id=name,route=name,depart=str(i*350),departLane='best')
    save(trial,folder/'smoke.rou.xml')
    end=(len(routes)+1)*350
    if geometry_only:
        root=ET.parse(net_path).getroot()
        for program in root.findall('tlLogic'):
            links=[c for c in root.findall('connection') if c.get('tl')==program.get('id')]
            width=len(program.find('phase').get('state'))
            program.set('programID','isolated_route_geometry_test')
            program[:]=[]
            for route in routes.values():
                pairs=set(zip(route,route[1:]))
                state=['r']*width
                for link in links:
                    if (link.get('from'),link.get('to')) in pairs:
                        state[int(link.get('linkIndex'))]='G'
                ET.SubElement(program,'phase',duration='350',state=''.join(state))
            program.set('offset','0')
        net_path=folder/'smoke_geometry.net.xml'
        save(root,net_path)
    proc=subprocess.run([str(tools/'sumo.exe'),'-n',str(net_path.resolve()),'-r','smoke.rou.xml',
                         '-e',str(end),'--seed','42','--time-to-teleport','300',
                         '--collision.action','warn','--no-step-log','true','--duration-log.statistics','true',
                         '--tripinfo-output','smoke.tripinfo.xml','--collision-output','smoke.collisions.xml'],
                        cwd=folder,env={**os.environ,'SUMO_HOME':str(tools.parent)},
                        capture_output=True,text=True)
    (folder/'smoke.log').write_text(proc.stdout+proc.stderr,encoding='utf-8')
    trips={t.get('id'):t.attrib for t in ET.parse(folder/'smoke.tripinfo.xml').getroot()
           if t.tag=='tripinfo' and float(t.get('arrival','-1'))>=0}
    collisions=len(ET.parse(folder/'smoke.collisions.xml').getroot().findall('collision'))
    teleport_lines=[line for line in proc.stderr.splitlines() if 'teleporting vehicle' in line.lower()]
    teleported={name for name in trips if any("Teleporting vehicle '"+name+"'" in line
                                             for line in teleport_lines)}
    completed=trips.keys()-teleported
    return {'assigned':len(routes),'arrived':len(completed),'missing_ids':sorted(routes.keys()-completed),
            'passed_full_routes':sorted(k for k in completed if k.startswith('full_')),
            'collisions':collisions,'teleport_messages':len(teleport_lines),
            'teleport_timeout_s':300,'return_code':proc.returncode}


def make_plots(folder,net,root,data,gis,ports,metrics):
    external=[line for lane,(edge,line,_) in net.lanes.items() if edge not in net.internal]
    internal=[line for lane,(edge,line,_) in net.lanes.items() if edge in net.internal]
    boundary=[line for item in gis for line in item if len(line)>1]
    sample=data.iloc[::24]
    junctions={j.get('id'):j for j in root.findall('junction')}
    def frame(ax,limits,junction_labels):
        ax.set_facecolor('#f1f5f6')
        ax.add_collection(LineCollection(boundary,linewidths=.5,colors='#aeb9bf',alpha=.58))
        in_view=sample.loc[sample.x.between(*limits[:2]) & sample.y.between(*limits[2:])]
        ax.scatter(in_view.x,in_view.y,s=2,color='#e07140',alpha=.32,linewidths=0)
        ax.add_collection(LineCollection(internal,linewidths=.7,colors='#078c85',alpha=.85))
        ax.add_collection(LineCollection(external,linewidths=1.1,colors='#214b72',alpha=.9))
        for j in junction_labels:
            for arm in ports[j].values():
                for shape in lane_shapes(net,[arm[0]]):
                    vector=shape[-1]-shape[-2]
                    normal=np.array([-vector[1],vector[0]])
                    step=1.55*normal/np.linalg.norm(normal)
                    ax.plot(*np.array([shape[-1]-step,shape[-1]+step]).T,color='#be2553',lw=2.2,zorder=9)
            if len(junction_labels)>1:
                center=junctions[j]
                ax.annotate(j,(float(center.get('x')),float(center.get('y'))),xytext=(28,14),
                            textcoords='offset points',fontsize=11,fontweight='bold',color='#132c43',
                            arrowprops={'arrowstyle':'-','color':'#526575'})
        ax.set(xlim=limits[:2],ylim=limits[2:],aspect='equal',xlabel='Local X (m)',ylabel='Local Y (m)')
        ax.grid(alpha=.17,zorder=0)
    legend=[Line2D([0],[0],color='#aeb9bf',label='Historical GIS'),
            Line2D([0],[0],marker='o',ls='',color='#e07140',label='Observed trajectory sample'),
            Line2D([0],[0],color='#214b72',label='Lane centerline'),
            Line2D([0],[0],color='#078c85',label='Internal connection'),
            Line2D([0],[0],color='#be2553',label='Model stop line')]
    overview=plt.figure(figsize=(8.6,10.5),layout='constrained')
    ax=overview.add_subplot()
    frame(ax,(-140,70,-37,542),list(LIMITS))
    ax.set_title('Lankershim Boulevard  |  Four-junction geometry',fontweight='bold',pad=13)
    ax.legend(handles=legend,loc='upper right',fontsize=8)
    overview.savefig(folder/'corridor_overview.png',dpi=170)
    plt.close(overview)
    fig,axes=plt.subplots(2,2,figsize=(12,11),layout='constrained')
    titles=['US 101 off-ramp','Campo de Cahuenga / Universal Hollywood',
            'MTA Driveway / Main Street','Valley Heart / James Stewart']
    for j,ax,title in zip(LIMITS,axes.flat,titles):
        frame(ax,LIMITS[j],[j])
        ax.set_title(f'{j}  |  {title}',fontweight='bold',loc='left',fontsize=11)
    fig.suptitle('Historical geometry and reconstructed intersection details',fontweight='bold',fontsize=16)
    axes[1,0].legend(handles=legend,fontsize=8,loc='lower left')
    fig.savefig(folder/'corridor_junctions_4panel.png',dpi=170)
    plt.close(fig)
    results=[r for r in metrics['held_out_recording_centerline_error'] if r['frames']>=30]
    fig,ax=plt.subplots(figsize=(9.2,4.2),layout='constrained')
    captions=[f"Section {r['section']}  {r['direction']}" for r in results]
    ax.barh(captions,[r['p95_m'] for r in results],
            color=['#174d76' if r['direction']=='NB' else '#078c85' for r in results])
    ax.axvline(1.75,ls='--',color='#be2553',label='1.75 m diagnostic threshold')
    for index,row in enumerate(results):
        ax.text(row['p95_m']+.025,index,f"{row['p95_m']:.2f} m",va='center',fontsize=9)
    ax.set(xlabel='Distance to nearest same-direction lane centerline (m)',xlim=(0,2.05))
    ax.set_title('Centerline alignment  |  Second recording (P95)',loc='left',fontweight='bold')
    ax.invert_yaxis()
    ax.grid(axis='x',alpha=.2)
    ax.legend(loc='lower right')
    fig.savefig(folder/'corridor_centerline_audit.png',dpi=170)
    plt.close(fig)


def run(folder,gis_path,tools):
    candidate=folder/'corridor.net.xml'
    root=ET.parse(candidate).getroot()
    references=json.loads((folder/'corridor_geometry_reference.json').read_text('utf-8'))
    ports={**references['ports'],**PORTS}
    net=Network(candidate)
    data=raw_tracks()
    independent=data.loc[data.recording.eq(data.recording.max())]
    counts,movements,seams,dead,isolated=links_and_seams(net,root,ports)
    review=folder.parent/'review'
    verification=folder.parent/'verification'
    review.mkdir(exist_ok=True)
    verification.mkdir(exist_ok=True)
    metrics=dict(network_sha256=digest(candidate),j2_source_sha256=digest(REFERENCE),
                 j2_retention=retained_j2(root),j2_image_check=j2_image_check(root),
                 approach_lane_counts=counts,turn_reachability=movements,
                 corridor_through={d:lane_path(net,route) for d,route in THROUGH.items()},
                 lane_join_geometry=seams,dead_approach_lanes=dead,lanes_without_direct_incoming_link=isolated,
                 held_out_recording_centerline_error=residuals(net,independent),
                 observed_crossing_coverage=observed_crossings(net,independent,ports,movements),
                 section_boundary_proxy=section_boundary_proxy(net,independent,ports),
                 adjacent_intersection_spacing_m=pavement_spacing(net),
                 turn_bay_lengths=turn_bays(net),
                 historical_stopline_offsets={'J1':None,'J3':None,'J4':None,
                                              'evidence_source':'unverified_missing_reference'},
                 queue_continuity_and_columns={'status':'not_evaluated_without_field_demand_and_signal'},
                 smoke=smoke(verification/'geometry_smoke',candidate,ports,movements,tools,True),
                 preview_program_smoke=smoke(verification/'preview_smoke',candidate,ports,movements,tools,False))
    write_json(review/'corridor_audit.json',metrics)
    make_plots(review,net,root,data,json.loads(gis_path.read_text('utf-8')),ports,metrics)
    config=ET.Element('configuration')
    ET.SubElement(ET.SubElement(config,'input'),'net-file',value='corridor.net.xml')
    save(config,folder/'corridor.sumocfg')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--folder',type=Path,required=True)
    parser.add_argument('--gis',type=Path,required=True)
    parser.add_argument('--sumo-bin',type=Path,default=TOOLS)
    args=parser.parse_args()
    run(args.folder,args.gis,args.sumo_bin)
