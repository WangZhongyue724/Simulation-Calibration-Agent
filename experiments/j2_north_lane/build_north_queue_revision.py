"""Rebuild the north approach with both left-turn lanes available before GAR."""
import argparse
import json
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import pandas as pd

ROOT = Path(__file__).resolve().parents[2]
NETWORK = ROOT / 'configs/network'
SOURCE = ROOT/'outputs/experiments/four_approaches_min_gap/sim'
sys.path.insert(0,str(ROOT/'src/reconstruction/demand'))
from initialize_observed import core, simulate_aligned

OBS_COLUMNS=['trajectory','global_time','x','y','v_vel','v_length','v_width','heading']
NORTH_310_GATE=('y',310,-1,-28.,-13.4)


def write(tree, file):
    ET.indent(tree,space='  ')
    ET.ElementTree(tree).write(file,encoding='utf-8',xml_declaration=True)


def attributes_for_links(network):
    return {
        c.get('linkIndex'):(c.get('from'),c.get('fromLane'),c.get('to'),c.get('toLane'))
        for c in network.findall("./connection[@tl='J2']")
    }


def observed_lane_demand():
    cohort=pd.read_csv(SOURCE/'complete_cohort.csv')
    north_left=cohort[(cohort.approach=='N') & (cohort.exit_side=='E')]
    data=pd.read_csv(SOURCE/'post_entry_observed_trajectories.csv')
    observed=data[data.trajectory.isin(north_left.trajectory)&data.lane_id.isin([11,12])]
    preferred=observed[observed.y.between(217,240)].groupby('trajectory').lane_id.agg(lambda s:s.mode().iloc[0])
    return {ident:int(lane) for ident,lane in preferred.items()}


def move_north_requests(output):
    cohort=pd.read_csv(output/'complete_cohort.csv')
    north=cohort[(cohort.approach=='N') & ~cohort.initial_at_083000]
    data=core.get_data()
    data=data[data.vehicle_id.isin(north.vehicle_id)]
    previous=pd.read_csv(output/'observed_trajectories.csv')
    crossing_rows=[]
    samples=[previous]
    prior_start=previous.groupby('trajectory').global_time.min()
    for row in north.itertuples():
        track=data[data.vehicle_id==row.vehicle_id].sort_values('global_time')
        first_old=prior_start[row.trajectory]
        candidates=[event for event in core.crossings(track,*NORTH_310_GATE) if event[0]<first_old]
        if not candidates:
            raise ValueError(f'No observed crossing of the new north gate: {row.trajectory}')
        t,i,_=candidates[-1]
        extra=track.iloc[i+1:].loc[lambda rows:rows.global_time<first_old].copy()
        if extra.empty or extra.global_time.iloc[0]<core.T0 or t>=core.T1:
            raise ValueError(f'New crossing outside the demand window: {row.trajectory}')
        if not extra.global_time.diff().dropna().eq(100).all() or extra.global_time.iloc[-1]+100!=first_old:
            raise ValueError(f'Gap between new and previous input for {row.trajectory}')
        extra['heading']=core.observed_heading(track).loc[extra.index]
        extra['trajectory']=row.trajectory
        samples.append(extra[OBS_COLUMNS])
        changed=(t-core.T0)/1000
        crossing_rows.append({'trajectory':row.trajectory,'old_crossing_s':row.entry_time_s,
                              'new_crossing_s':changed,'advance_s':row.entry_time_s-changed})
        cohort.loc[row.Index,'entry_time_s']=changed
    cohort.to_csv(output/'complete_cohort.csv',index=False,encoding='utf-8-sig')
    pd.concat(samples).sort_values(['global_time','trajectory']).to_csv(
        output/'observed_trajectories.csv',index=False,float_format='%.8f',encoding='utf-8-sig')
    pd.DataFrame(crossing_rows).to_csv(output/'north_gate_crossing_adjustment.csv',index=False,float_format='%.4f')


def prepare(output, keep_clear, use_lane_demand, throat_y, north_boundary, strategic, assertive=None):
    output.mkdir(parents=True,exist_ok=True)
    for name in ('complete_cohort.csv','complete_cohort.rou.xml','observed_trajectories.csv',
                 'comparison.sumocfg','candidate_tls_timeline.csv'):
        shutil.copyfile(SOURCE/name,output/name)
    inputs=output/'network_sources'
    inputs.mkdir(exist_ok=True)
    nodes=ET.parse(NETWORK/'j2.nod.xml').getroot()
    ET.SubElement(nodes,'node',id='N_LEFT_ENTRY',x='-12.5',y=str(throat_y),type='priority',radius='0.1')
    if north_boundary==310:
        ET.SubElement(nodes,'node',id='N_UPSTREAM',x='-20.86',y='310',type='dead_end',
                      shape='-39,310 0,310 0,310.01 -39,310.01')
    write(nodes,inputs/'nodes.nod.xml')
    edges=ET.parse(NETWORK/'j2.edg.xml').getroot()
    top=edges.find("./edge[@id='N_top']")
    top.set('to','N_LEFT_ENTRY')
    if north_boundary==310:
        top.set('from','N_UPSTREAM')
    geometry=json.loads((NETWORK/'geometry.json').read_text('utf-8'))
    def trim(points):
        before=[p for p in points if p[1]>throat_y]
        above,below=next((a,b) for a,b in zip(points,points[1:]) if a[1]>throat_y>=b[1])
        ratio=(above[1]-throat_y)/(above[1]-below[1])
        return [*before,(above[0]+ratio*(below[0]-above[0]),throat_y)]
    top_points=[trim(lane['points']) for lane in geometry['N_top']]
    if north_boundary==310:
        # Per-lane empirical medians upstream of the former y=280 entry.
        extension=[
            [(-23.90,310),(-22.91,300),(-22.44,290)],
            [(-20.86,310),(-19.83,300),(-19.50,290)],
            [(-17.68,310),(-16.58,300),(-16.24,290)],
        ]
        top_points=[upstream+points for upstream,points in zip(extension,top_points)]
    for index,lane in enumerate(top.findall('lane')):
        points=top_points[index]
        lane.set('shape',' '.join(f'{x:.4f},{y:.4f}' for x,y in points))
    top.set('shape',top.findall('lane')[1].get('shape'))
    approach=ET.SubElement(edges,'edge',{**top.attrib,'id':'N_left_entry','from':'N_LEFT_ENTRY','to':'GAR',
                                      'numLanes':'3' if use_lane_demand else '5'})
    for index,lane in enumerate(geometry['N_up']):
        # Position estimates are medians of observations carrying each lane code.
        left_estimate={235:(-9.27,-6.06),240:(-9.9,-6.5),245:(-10.39,-7.19),
                       250:(-10.8,-8.3),255:(-11.31,-9.30),260:(-11.8,-9.9)}
        x0=top_points[index][-1][0] if index<3 else left_estimate[throat_y][index-3]
        shape=' '.join(f'{x:.4f},{y:.4f}' for x,y in [(x0,throat_y),*lane['points']])
        target, lane_index = approach, index
        if use_lane_demand and index>=3:
            target=ET.SubElement(edges,'edge',{**approach.attrib,'id':f'N_left_{lane["raw"]}',
                                             'numLanes':'1','shape':shape})
            lane_index=0
        ET.SubElement(target,'lane',index=str(lane_index),width=str(lane['width']),
                      shape=shape,allow='passenger bus truck motorcycle')
    approach.set('shape',approach.findall('lane')[2].get('shape'))
    write(edges,inputs/'edges.edg.xml')
    connections=ET.parse(NETWORK/'j2.con.xml').getroot()
    for row in connections.findall("./connection[@from='N_top']"):
        connections.remove(row)
    for index in range(5):
        edge=f'N_left_{15-index}' if use_lane_demand and index>=3 else 'N_left_entry'
        lane='0' if edge!='N_left_entry' else str(index)
        ET.SubElement(connections,'connection',{'from':'N_top','to':edge,
                      'fromLane':str(min(index,2)), 'toLane':lane})
        row=ET.SubElement(connections,'connection',{'from':edge,'to':'N_mid',
                          'fromLane':lane,'toLane':str(index)})
        if index>=3 and not keep_clear:
            row.set('keepClear','false')
    ET.SubElement(connections,'connection',{'from':'N_left_entry','to':'G_out','fromLane':'2','toLane':'0'})
    write(connections,inputs/'connections.con.xml')
    subprocess.run([shutil.which('netconvert') or 'netconvert',
        '--node-files',str(inputs/'nodes.nod.xml'),'--edge-files',str(inputs/'edges.edg.xml'),
        '--connection-files',str(inputs/'connections.con.xml'),
        '--tllogic-files',str(NETWORK/'j2.tll.xml'),
        '--output-file',str(output/'diagnostic.net.xml'),
        '--offset.disable-normalization','true','--no-turnarounds','true','--junctions.corner-detail','8'],
        check=True,capture_output=True,text=True)
    prior=ET.parse(SOURCE/'diagnostic.net.xml').getroot()
    network=ET.parse(output/'diagnostic.net.xml').getroot()
    if attributes_for_links(prior)!=attributes_for_links(network):
        raise ValueError('J2 signal link mapping changed')
    program=network.find("./tlLogic[@id='J2']")
    index=list(network).index(program)
    network.remove(program)
    network.insert(index,prior.find("./tlLogic[@id='J2']"))
    write(network,output/'diagnostic.net.xml')
    routes=ET.parse(output/'complete_cohort.rou.xml').getroot()
    overrides={name:value for name,value in {'lcStrategic':strategic,'lcAssertive':assertive}.items()
               if value is not None}
    if overrides:
        cohort=pd.read_csv(output/'complete_cohort.csv')
        north=set(cohort.loc[cohort.approach=='N','trajectory'])
        for typ in routes.findall('vType'):
            if typ.get('id').removeprefix('type_') in north:
                for name,value in overrides.items():
                    typ.set(name,str(value))
    preferred=observed_lane_demand() if use_lane_demand else {}
    applied={}
    fallback={11:0,12:0}
    for route in routes.findall('route'):
        edges=route.get('edges').split()
        if edges[0]=='N_top':
            ident=route.get('id').removeprefix('route_')
            through='N_left_entry'
            if use_lane_demand and 'J2_E_out' in edges:
                lane=preferred.get(ident)
                if lane is None:
                    lane=min(fallback,key=fallback.get)
                    fallback[lane]+=1
                through=f'N_left_{lane}'
                applied[ident]={'raw_lane':lane,'source':'observed_upstream_lane' if ident in preferred else 'balanced_unresolved'}
            route.set('edges',' '.join(['N_top',through,*edges[1:]]))
    write(routes,output/'complete_cohort.rou.xml')
    meta=json.loads((SOURCE/'manifest.json').read_text('utf-8'))
    for name in ('video','simulation_checks','artifacts_sha256'):
        meta.pop(name,None)
    meta['north_queue_revision']={'dual_left_starts_y_m':throat_y,'gar_keep_clear_left':keep_clear,
                                 'observed_lane_demand':use_lane_demand}
    if north_boundary==310:
        move_north_requests(output)
        meta['gates']['N']['entry']=NORTH_310_GATE
        meta['north_queue_revision']['north_boundary_y_m']=310
    for name,value in overrides.items():
        meta['north_queue_revision'][f'north_{name}']=value
    if applied:
        pd.DataFrame([{'trajectory':ident,**row} for ident,row in applied.items()]).to_csv(
            output/'north_left_lane_demand.csv',index=False)
    (output/'manifest.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--allow-queue-in-gar',action='store_true')
    parser.add_argument('--observed-lane-demand',action='store_true')
    parser.add_argument('--queue-checked-north',action='store_true')
    parser.add_argument('--emergency-clearance-test',action='store_true')
    parser.add_argument('--throat-y',type=int,choices=(235,240,245,250,255,260),default=240)
    parser.add_argument('--north-boundary-y',type=int,choices=(280,310),default=280)
    parser.add_argument('--north-lc-strategic',type=float)
    parser.add_argument('--north-lc-assertive',type=float)
    args=parser.parse_args()
    output=args.output.resolve()
    prepare(output,not args.allow_queue_in_gar,args.observed_lane_demand,args.throat_y,
            args.north_boundary_y,args.north_lc_strategic,args.north_lc_assertive)
    simulate_aligned(signal_mode='absolute_timeline',directory=output,require_complete=False,
                     initial_lane_anchors={'S1-174':'S_in_4','S1-172':'E_in_2'},
                     queue_checked_north=args.queue_checked_north,
                     north_queue_use_emergency_decel=args.emergency_clearance_test)
