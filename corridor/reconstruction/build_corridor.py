"""Construct a geometry-review network for the four NGSIM Lankershim junctions."""

import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[2]
REFERENCE = ROOT/'outputs/evaluation_validation/j2_gar00_keepclear_20261127/candidate/seed42/simulation/diagnostic.net.xml'
TOOLS = Path('C:/Program Files (x86)/SUMO/bin')
NAMES = {'J1':'US 101 Lankershim off-ramp','J2':'Campo de Cahuenga Way / Universal Hollywood Dr.',
         'J3':'MTA Driveway / Main Street','J4':'Valley Heart Drive / James Stewart Avenue'}
ALLOW = 'passenger bus truck motorcycle'
J2_GEOMETRY_REVISIONS = {
    'edge': {'E_in', 'N_left_entry', ':J2_6', ':J2_7', ':J2_8', ':N_LEFT_ENTRY_0'},
    'junction': {'J2', 'N_LEFT_ENTRY'},
}


def save(root,path):
    ET.indent(root,space='  ')
    ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)


def points(shape):
    return np.array([tuple(map(float,p.split(',')[:2])) for p in shape.split()])


def format_shape(coords):
    return ' '.join(f'{x:.3f},{y:.3f}' for x,y in coords)


def update_shape(lane, shape):
    lane.set('shape',format_shape(shape))
    lane.set('length',f'{np.linalg.norm(np.diff(shape,axis=0),axis=1).sum():.2f}')


def j2_east_reference_x(y):
    return 16.5-.20*(y-133.)


def revise_corridor_j2_geometry(root):
    # Use the previously digitized eastern crosswalk edge in the corridor copy.
    # The original standalone scenario continues to use its original stop line.
    lanes={lane.get('id'):lane for lane in root.findall('edge/lane')}
    for link in root.findall("connection[@from='E_in']"):
        ingress=lanes['E_in_'+link.get('fromLane')]
        via=lanes[link.get('via')]
        lead=points(ingress.get('shape'))
        lead[-1,0]=j2_east_reference_x(lead[-1,1])
        exit_shape=points(via.get('shape'))
        tail=exit_shape[exit_shape[:,0]<lead[-1,0]-.10]
        if not len(tail) or not np.array_equal(tail[-1],exit_shape[-1]):
            raise ValueError('East stop line would remove the downstream endpoint')
        update_shape(ingress,lead)
        update_shape(via,np.vstack([lead[-1],tail]))
    j2=root.find("junction[@id='J2']")
    boundary=points(j2.get('shape'))
    for y in (130.,141.):
        boundary[boundary[:,1]==y,0]=j2_east_reference_x(y)
    j2.set('shape',format_shape(boundary))

    members=root.findall("./edge[@id='E_in']/lane")
    length=np.mean([float(lane.get('length')) for lane in members])
    for lane in members:
        lane.set('length',f'{length:.2f}')

    for link in root.findall("connection[@from='N_top'][@to='C23_SB_TAPER']"):
        via=lanes[link.get('via')]
        shape=points(via.get('shape'))
        shape[0]=points(lanes['N_top_'+link.get('fromLane')].get('shape'))[-1]
        update_shape(via,shape)

    for link in root.findall("connection[@from='N_left_entry']"):
        ingress=lanes['N_left_entry_'+link.get('fromLane')]
        via=lanes[link.get('via')]
        shape=points(ingress.get('shape'))
        shape[-1]=points(via.get('shape'))[0]
        update_shape(ingress,shape)
    members=root.findall("./edge[@id='N_left_entry']/lane")
    length=np.mean([float(lane.get('length')) for lane in members])
    for lane in members:
        lane.set('length',f'{length:.2f}')


def fit_j1_ramp(net_path, observations):
    """Fit supported ramp-to-north curves using the first recording only."""
    root=ET.parse(net_path).getroot()
    lanes={l.get('id'):l for l in root.findall('edge/lane')}
    cohort=observations.loc[observations.recording.eq(observations.recording.min())&
                            observations.int_id.eq(1)].sort_values('frame_id')
    visits=cohort.groupby('vehicle_id')
    first,last=visits.first(),visits.last()
    complete=first.index[(first.x>=18)&(last.y>=26)]
    origins=first.loc[complete,'y'].ge(17.5).map({True:0,False:1})
    targets=np.array([points(lanes[f'C12_NB_{i}'].get('shape'))[0,0] for i in range(4)])
    destinations=np.abs(last.loc[complete,'x'].to_numpy()[:,None]-targets).argmin(axis=1)
    for link in root.findall("connection[@from='J1_E_in'][@to='C12_NB']"):
        src,dst=int(link.get('fromLane')),int(link.get('toLane'))
        via=lanes[link.get('via')]
        via_edge=via.get('id').rsplit('_',1)[0]
        outgoing=root.find(f"./connection[@from='{via_edge}'][@fromLane='{via.get('index')}']")
        if outgoing is None or outgoing.get('via'):
            continue
        people=complete[(origins.to_numpy()==src)&(destinations==dst)]
        if len(people)<5:
            continue
        current=points(via.get('shape'))
        begin,end=current[0],current[-1]
        trace=cohort.loc[cohort.vehicle_id.isin(people)]
        fitted=[begin]
        for y in np.arange(18.,29.,2.):
            if begin[1]+1.5<y<end[1]-1.5:
                samples=trace.loc[(trace.y-y).abs()<=.65]
                if samples.vehicle_id.nunique()>=5:
                    fitted.append((float(samples.groupby('vehicle_id').x.median().median()),y))
        if len(fitted)>1:
            update_shape(via,np.array([*fitted,end]))
    save(root,net_path)

def retain_j2(net_path, base):
    """Keep the verified geometry and conflict rules through the corridor splice."""
    root = ET.parse(net_path).getroot()
    fixed_nodes = {j.get('id') for j in base.findall('junction')} - {'S','N','N_UPSTREAM','N_LEFT_ENTRY'}
    prefixes = tuple(f':{j}_' for j in fixed_nodes if not j.startswith(':'))
    def internal_in_reference_zone(identifier):
        return identifier is not None and identifier.startswith(prefixes)

    # netconvert can renumber garage links when the upstream edge shape changes.
    # Restore that complete internal subgraph as one unit.
    for tag,key in [('edge','id'),('junction','id'),('connection','from')]:
        original=[e for e in base.findall(tag) if (e.get(key) or '').startswith(':GAR_')]
        generated=[e for e in root.findall(tag) if (e.get(key) or '').startswith(':GAR_')]
        anchor=generated[0] if generated else root.findall(tag)[-1]
        index=list(root).index(anchor)
        for entry in generated:
            root.remove(entry)
        for offset,entry in enumerate(original):
            root.insert(index+offset,deepcopy(entry))

    for entry in list(root):
        if entry.tag in {'edge','junction'} and internal_in_reference_zone(entry.get('id')):
            if base.find(f"{entry.tag}[@id='{entry.get('id')}']") is None:
                root.remove(entry)
        elif entry.tag == 'connection' and internal_in_reference_zone(entry.get('from')):
            key=tuple(entry.get(k) for k in ('from','to','fromLane','toLane'))
            if not any(key==tuple(c.get(k) for k in ('from','to','fromLane','toLane'))
                       for c in base.findall('connection')):
                root.remove(entry)
    old_connections = {(c.get('from'), c.get('to'), c.get('fromLane'), c.get('toLane')):c
                       for c in base.findall('connection') if c.get('from')!='N_top'
                       and not c.get('from').startswith(':N_LEFT_ENTRY_')}
    new_connections = {(c.get('from'), c.get('to'), c.get('fromLane'), c.get('toLane')):c
                       for c in root.findall('connection')}
    if old_connections.keys() - new_connections.keys():
        raise ValueError('Corridor conversion dropped connections from the J2 reference')
    for tag in ('edge','junction','tlLogic'):
        original = {e.get('id'):e for e in base.findall(tag)}
        for i,e in enumerate(root):
            key=e.get('id')
            if e.tag != tag or key not in original or (tag=='junction' and key not in fixed_nodes):
                continue
            if tag=='edge' and (key=='N_left_entry' or key.startswith(':N_LEFT_ENTRY_')):
                continue
            new=deepcopy(original[key])
            if tag=='edge' and e.get('function')!='internal':
                new.attrib.update({'from':e.get('from'),'to':e.get('to')})
            root[i]=new
    for index, entry in enumerate(root):
        if entry.tag=='connection':
            key=tuple(entry.get(k) for k in ('from','to','fromLane','toLane'))
            if key in old_connections:
                root[index]=deepcopy(old_connections[key])
        if entry.tag=='tlLogic' and entry.get('id')!='J2':
            entry.set('programID','geometry_preview_unverified')
    lanes={lane.get('id'):lane for lane in root.findall('edge/lane')}
    successors={(c.get('from')+'_'+c.get('fromLane'),c.get('to'),c.get('toLane')):c.get('via')
                for c in root.findall('connection') if c.get('from').startswith(':')}
    for c in root.findall("connection[@to='N_top']"):
        if c.get('tl')!='J3' or not c.get('via'):
            continue
        target=lanes['N_top_'+c.get('toLane')]
        last=c.get('via')
        while onward:=successors.get((last,'N_top',c.get('toLane'))):
            last=onward
        connector=lanes[last]
        shape=points(connector.get('shape'))
        shape[-1]=points(target.get('shape'))[0]
        connector.set('shape',format_shape(shape))
        connector.set('length',f'{np.linalg.norm(np.diff(shape,axis=0),axis=1).sum():.2f}')
    revise_corridor_j2_geometry(root)
    save(root,net_path)


def raw_tracks():
    fields = ['vehicle_id','frame_id','global_time','global_x','global_y','lane_id',
              'direction','movement','section_id','int_id','v_vel']
    df = pd.read_csv(ROOT/'data/raw/trajectories.csv',usecols=fields)
    transform = json.loads((ROOT/'configs/network/coordinate_transform.json').read_text('utf-8'))
    xy = (df[['global_x','global_y']].to_numpy()-transform['global_origin_ft']) @ np.array(transform['matrix'])+transform['sumo_offset_m']
    return df.assign(x=xy[:,0],y=xy[:,1],recording=df.global_time-df.frame_id*100)


def build(output,df,reference,tools):
    output.mkdir(parents=True,exist_ok=False)
    base = ET.parse(reference).getroot()
    def cmd(*args):
        tool_env={**os.environ,'SUMO_HOME':str(tools.parent)}
        result=subprocess.run([str(tools/'netconvert.exe'),*map(str,args)],capture_output=True,text=True,env=tool_env)
        with (output/'netconvert.log').open('a',encoding='utf-8') as f:
            f.write(result.stdout+result.stderr)
        result.check_returncode()
    prefix = output/'source_j2'
    cmd('--sumo-net-file',reference,'--plain-output-prefix',prefix)
    nodes,edges,connections = (ET.parse(prefix.with_suffix('.'+ext+'.xml')).getroot() for ext in ('nod','edg','con'))
    node_map = {n.get('id'):n for n in nodes.findall('node')}
    edge_map = {e.get('id'):e for e in edges.findall('edge')}
    original_lanes = {e.get('id'):[points(l.get('shape')) for l in e.findall('lane')]
                      for e in base.findall('edge') if e.get('function')!='internal'}
    model = {}
    movement_refs = {}
    training = df.loc[df.recording.eq(df.recording.min()) & df.section_id.ne(0)]
    native_codes = {}

    def node(name,x,y,kind='priority',radius='.10',polygon=None):
        attrs = dict(id=name,x=str(x),y=str(y),type=kind,radius=radius)
        if kind=='traffic_light':
            attrs['tl']=name
        if polygon:
            attrs['shape']=format_shape(polygon)
        node_map[name]=ET.SubElement(nodes,'node',attrs)

    def edge(name,start,end,lanes,road='Lankershim Boulevard',code=None,branch=False):
        e=ET.SubElement(edges,'edge',dict(id=name,**{'from':start,'to':end},numLanes=str(len(lanes)),
                          priority='2' if branch else '3',speed='8.33' if branch else '13.89',
                          spreadType='center',shape=format_shape(lanes[len(lanes)//2]),name=road,allow=ALLOW))
        for k,line in enumerate(lanes):
            ET.SubElement(e,'lane',dict(index=str(k),shape=format_shape(line),width='3.2',allow=ALLOW))
        edge_map[name]=e
        native_codes[name]=code
        model[name]={'from':start,'to':end,'lanes':len(lanes),'evidence':'alignment fitted to trajectories'
                     if not branch else 'historical schematic and visible trajectories; outer tails estimated'}

    def link(a,b,i,j):
        ET.SubElement(connections,'connection',dict(**{'from':a,'to':b},fromLane=str(i),toLane=str(j)))

    def move(j,a,b,pairs):
        ea,eb=ports[j][a][0],ports[j][b][1]
        for i,k in pairs:
            link(ea,eb,i,k)
        movement_refs.setdefault(j,[]).append([ea,eb])

    def line(start,end):
        return [start,end]

    def point_rows(xs,ys):
        return list(zip(xs,ys if isinstance(ys,list) else [ys]*len(xs)))

    def rows(start,finish):
        return [line(a,b) for a,b in zip(start,finish)]

    def fit(direction,code,y,default):
        near=training.loc[(training.direction==direction)&(training.lane_id==code)&
                          (training.y-y).abs().le(1.5)]
        return float(near.x.median()) if len(near)>=15 else default

    def section_curves(starts,ends,direction,codes,knots):
        lanes=[]
        for start,end,code in zip(starts,ends,codes):
            valid=[y for y in knots if min(start[1],end[1])+1<y<max(start[1],end[1])-1]
            ordered=sorted(valid,reverse=direction==4)
            shape=[start]
            for y in ordered:
                linear=np.interp(y,sorted((start[1],end[1])),
                                 [start[0],end[0]] if direction==2 else [end[0],start[0]])
                shape.append((fit(direction,code,y,linear),y))
            lanes.append([*shape,end])
        return lanes

    for name in ('S','N'):
        join=node_map[name]
        join.attrib.update(type='priority',radius='0')
    obsolete=node_map.pop('N_UPSTREAM')
    nodes.remove(obsolete)
    edge_map['N_top'].set('from','J3')
    for c in list(connections):
        if c.get('from') in ('J2_S_out','N_out') and not c.get('to'):
            connections.remove(c)

    # Only one extra lane fits beside the opposing lanes around y=275 m.
    # Start the second lane farther along, where the median tapers away.
    node('C23_SB_SPLIT',-14.5,253.,radius='0')
    node_map['N_LEFT_ENTRY'].set('radius','0')
    south_base=original_lanes['N_left_entry']
    def at_y(shape,y):
        ordered=shape[np.argsort(shape[:,1])]
        return float(np.interp(y,ordered[:,1],ordered[:,0])),y

    taper_start=[at_y(shape,274.5) for shape in south_base[:3]]+[(-12.35,267.)]
    taper_end=[at_y(shape,253.) for shape in south_base[:3]]+[(-11.37,253.)]
    edge('C23_SB_TAPER','N_LEFT_ENTRY','C23_SB_SPLIT',rows(taper_start,taper_end))
    south_edge=edge_map['N_left_entry']
    south_edge.set('from','C23_SB_SPLIT')
    for i,lane in enumerate(south_edge.findall('lane')):
        shape=south_base[i]
        start=at_y(shape,253.) if i<3 else ((-11.37,253.) if i==3 else (-7.96,245.))
        tail=shape[shape[:,1]<start[1]-2]
        lane.set('shape',format_shape(np.vstack([start,tail])))
    south_edge.set('shape',south_edge.findall('lane')[2].get('shape'))
    for c in list(connections.findall("connection[@from='N_top'][@to='N_left_entry']")):
        connections.remove(c)
    for i in range(3):
        link('N_top','C23_SB_TAPER',i,i)
    link('N_top','C23_SB_TAPER',2,3)
    for i in range(4):
        link('C23_SB_TAPER','N_left_entry',i,i)
    link('C23_SB_TAPER','N_left_entry',3,4)

    node('J1',12.3,19.0,'traffic_light','0',
         [(-3,29.5),(21,29.5),(25.5,21.8),(19.3,9.6),(16,6),(6,6),(-3,9)])
    node('J3',-15.0,325.5,'traffic_light','0',
         [(-37,311),(-37,332),(-30,338),(-16,342),(-1,342),(6,331),(6,316),(1,312),(-26,309)])
    node('J4',-57.1,458.0,'traffic_light','0',
         [(-69,438),(-54,442),(-30,451),(-34,473),(-53.6,481.8),
          (-66,472.9),(-81.6,462.5),(-86,455),(-80,444)])
    node('C34_S',-18.0,363.0)
    node('C34_N',-37.5,423.0)
    node('X1_S',14,-31,'dead_end')
    node('X1_E',51,-3,'dead_end')
    node('X3_W',-73,320,'dead_end')
    node('X3_E',41,343,'dead_end')
    node('X4_W',-111,432,'dead_end')
    node('X4_E',5,491,'dead_end')
    node('X4_N',-123,523,'dead_end')

    start=[p[0] for p in original_lanes['S_up']]
    # The three-to-four northbound transition is the ramp merge. These four output lanes remain distinct.
    j1_nout=point_rows([18.3,15.1,12.3,9.3],29.6)
    edge('C12_NB','J1','S',rows(j1_nout,start))
    j1_nin=point_rows([-2.0,1.3,4.7],29.6)
    edge('C21_SB','S','J1',rows([p[-1] for p in original_lanes['J2_S_out']],j1_nin))
    for i in range(4): link('C12_NB','S_up',i,i)
    for i in range(3): link('J2_S_out','C21_SB',i,i)
    edge('J1_S_in','X1_S','J1',rows([(14,-31),(10.8,-31)],[(13.6,6.4),(10.4,6.4)]))
    edge('J1_S_out','J1','X1_S',rows([(0.2,6.4),(3.5,6.4),(6.8,6.4)],[(0,-30),(3.3,-30),(6.6,-30)]))
    edge('J1_E_in','X1_E','J1',rows([(51,3),(48,0),(45,-3)],[(24.5,19.7),(22.1,15.1),(20.1,11.1)]),
         'US 101 off-ramp',branch=True)

    seam=[p[-1] for p in original_lanes['N_out']]
    j3_sout=[p[0] for p in original_lanes['N_top']]
    bay_y=282
    node('C23_BAY',-7.1,bay_y)
    regular=[-.12,-4.64,-7.81]
    edge('C23_NB','N','C23_BAY',rows(seam,point_rows(regular,bay_y)),code=(2,[3,2,1]))
    j3_sin=point_rows([-.3,-3.7,-6.8,-10.4,-13.8],[312.5,312,311.5,311,310.2])
    bay_start=[(1.23,289),*point_rows(regular,bay_y),(-10.8,284.5)]
    edge('J3_S_in','C23_BAY','J3',
         section_curves(bay_start,j3_sin,2,[31,3,2,1,11],[296,302,307]),code=(2,[31,3,2,1,11]))
    for i in range(3):link('N_out','C23_NB',i,i)
    for i in range(3):link('C23_NB','J3_S_in',i,i+1)
    link('C23_NB','J3_S_in',0,0)
    link('C23_NB','J3_S_in',2,4)
    # The lane axes on both branches come from the registered orthophoto.
    edge('J3_W_in','X3_W','J3',rows([(-73,315.1),(-73,318.3)],[(-37,316.0),(-37,319.2)]),
         'MTA Driveway',branch=True)
    edge('J3_W_out','J3','X3_W',rows([(-37,327.1),(-37,323.8)],[(-73,325.0),(-73,321.7)]),
         'MTA Driveway',branch=True)
    edge('J3_E_in','X3_E','J3',rows([(41,348.8),(41,345.2)],[(5,330.6),(5,327.1)]),
         'Main Street',branch=True)
    edge('J3_E_out','J3','X3_E',rows([(5,320.4),(5,324.0)],[(41,337.7),(41,341.3)]),
         'Main Street',branch=True)

    nb_codes,sb_codes=[4,3,2,1],[4,3,2,1]
    def anchors(direction,codes,y,guess):
        return point_rows([fit(direction,k,y,x) for k,x in zip(codes,guess)],y)
    nb_s=anchors(2,nb_codes,363,[-4,-7,-10,-13])
    nb_n=anchors(2,nb_codes,423,[-23,-26,-29,-33])
    sb_s=anchors(4,sb_codes,363,[-30,-27,-24,-21])
    sb_n=anchors(4,sb_codes,423,[-53,-50,-46,-43])
    j3_nout=point_rows([-2.3,-5.5,-8.7,-11.9],[342.3,341.9,341.5,341.1])
    j3_nin=point_rows([-28.8,-25.6,-22.4,-19.4,-15.8],[338.0,339.2,340.5,341.5,342.4])
    j4_sin=point_rows([-34.77,-38.06,-41.12,-43.93,-46.93],[450.42,448.85,447.30,445.88,444.85])
    j4_sout=point_rows([-60.80,-57.76,-54.55,-51.53],[437.99,439.31,440.90,442.33])
    edge('C34_NB_S','J3','C34_S',rows(j3_nout,nb_s),code=(2,nb_codes))
    edge('C43_SB_N','J4','C34_N',rows(j4_sout,sb_n),code=(4,sb_codes))
    edge('C34_NB_M','C34_S','C34_N',section_curves(nb_s,nb_n,2,nb_codes,range(369,423,6)),code=(2,nb_codes))
    edge('C43_SB_M','C34_N','C34_S',section_curves(sb_n,sb_s,4,sb_codes,range(369,423,6)),code=(4,sb_codes))
    edge('J4_S_in','C34_N','J4',section_curves([*nb_n,(nb_n[-1][0]-3.4,423)],j4_sin,2,
                                            [*nb_codes,11],[429,435,441]),code=(2,[*nb_codes,11]))
    edge('J3_N_in','C34_S','J3',rows([*sb_s,(sb_s[-1][0]+3.4,363)],j3_nin),code=(4,[*sb_codes,11]))
    for i in range(4):
        link('C34_NB_S','C34_NB_M',i,i)
        link('C34_NB_M','J4_S_in',i,i)
        link('C43_SB_N','C43_SB_M',i,i)
        link('C43_SB_M','J3_N_in',i,i)
    link('C34_NB_M','J4_S_in',3,4)
    link('C43_SB_M','J3_N_in',3,4)

    # J4 north arm: trace the markings in a common road-aligned coordinate system.
    # A shared smooth axis keeps lane widths and direction consistent between cross-sections.
    along=np.array([-.73,.68])
    along/=np.linalg.norm(along)
    cross=np.array([along[1],-along[0]])
    north_origin=np.array([-67.04,472.10])
    sb_offsets=[-14.75,-11.45,-8.15,-4.85,-1.65]
    nb_offsets=[11.55,8.25,4.95,1.65]
    def north_trace(offset,start,end,near_adjustment=0.):
        station=np.linspace(start,end,max(2,int(abs(end-start)/3)+2))
        # Preserve trajectory-supported positions close to the stop line, then
        # blend towards the markings beyond the tracked region.
        blend=np.clip((station-9.)/23.,0.,1.)
        weight=(1-blend)**2*(1+2*blend)
        lateral=offset-.0010*station**2+near_adjustment*weight
        return north_origin+station[:,None]*along+lateral[:,None]*cross

    pocket=46.
    join=north_trace(-6.5,pocket,pocket)[0]
    node('C4_N_BAY',*join)
    nb_observed=[14.,10.25,6.85,3.6]
    edge('J4_N_out','J4','X4_N',
         [north_trace(t,-2.5,73.,obs-t) for t,obs in zip(nb_offsets,nb_observed)])
    edge('J4_N_feeder','X4_N','C4_N_BAY',[north_trace(t,73.,pocket) for t in sb_offsets[:4]])
    edge('J4_N_in','C4_N_BAY','J4',
         [north_trace(t,pocket-5 if i==4 else pocket,.21*-t,[.25,.4,.45,.45,.65][i])
          for i,t in enumerate(sb_offsets)])
    for i in range(4):
        link('J4_N_feeder','J4_N_in',i,i)
    link('J4_N_feeder','J4_N_in',3,4)
    edge('J4_W_in','X4_W','J4',rows([(-110,424),(-112,427)],[(-78,443.5),(-80,446.4)]),
         'Valley Heart Drive',branch=True)
    edge('J4_W_out','J4','X4_W',rows([(-83.8,455),(-82,452.2)],[(-117,437),(-115,434)]),
         'Valley Heart Drive',branch=True)
    edge('J4_E_in','X4_E','J4',rows([(4,496),(6,493),(8,490)],[(-41.5,475.5),(-39.5,472.4),(-37.5,469.3)]),
         'James Stewart Avenue',branch=True)
    edge('J4_E_out','J4','X4_E',rows([(-35.5,466.2),(-33.5,463.1),(-31.5,460)],[(10,487),(12,484),(14,481)]),
         'James Stewart Avenue',branch=True)

    ports={'J1':{'S':('J1_S_in','J1_S_out'),'N':('C21_SB','C12_NB'),'E':('J1_E_in',None)},
           'J3':{'S':('J3_S_in','N_top'),'N':('J3_N_in','C34_NB_S'),'E':('J3_E_in','J3_E_out'),
                 'W':('J3_W_in','J3_W_out')},
           'J4':{'S':('J4_S_in','C43_SB_N'),'N':('J4_N_in','J4_N_out'),'E':('J4_E_in','J4_E_out'),
                 'W':('J4_W_in','J4_W_out')}}
    move('J1','S','N',[(0,1),(0,2),(1,2),(1,3)])
    move('J1','N','S',[(i,i) for i in range(3)])
    move('J1','E','N',[(0,0),(0,1),(1,1),(1,2),(1,3)])
    move('J1','E','S',[(2,2)])
    move('J3','S','N',[(i,i) for i in range(4)])
    move('J3','S','W',[(4,1)])
    move('J3','S','E',[(0,0)])
    move('J3','N','S',[(i+1,i) for i in range(3)])
    move('J3','N','E',[(4,1)])
    move('J3','N','W',[(0,0)])
    for source,opposite,left,right in [('W','E','N','S'),('E','W','S','N')]:
        move('J3',source,opposite,[(0,0)])
        move('J3',source,left,[(1,2)])
        move('J3',source,right,[(0,0)])
    move('J4','S','N',[(i,i) for i in range(4)])
    move('J4','S','W',[(4,1)])
    move('J4','S','E',[(0,0)])
    move('J4','N','S',[(i,i) for i in range(4)])
    move('J4','N','E',[(4,1),(4,2)])
    move('J4','N','W',[(0,0)])
    move('J4','W','E',[(0,0)])
    move('J4','W','S',[(0,0)])
    move('J4','W','N',[(1,2)])
    move('J4','E','W',[(1,0)])
    move('J4','E','N',[(0,0)])
    move('J4','E','S',[(1,2),(2,3)])
    for name,root in [('nod',nodes),('edg',edges),('con',connections)]:
        save(root,output/f'corridor.{name}.xml')
    cmd('--node-files',output/'corridor.nod.xml','--edge-files',output/'corridor.edg.xml',
        '--connection-files',output/'corridor.con.xml','--offset.disable-normalization','true',
        '--geometry.avoid-overlap','false','--junctions.corner-detail','8','--no-turnarounds','true',
        '--output-file',output/'corridor.net.xml')
    retain_j2(output/'corridor.net.xml',base)
    fit_j1_ramp(output/'corridor.net.xml',df)
    return base,ports,model,movement_refs,native_codes


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--j2-reference',type=Path,default=REFERENCE)
    parser.add_argument('--sumo-bin',type=Path,default=TOOLS)
    args=parser.parse_args()
    data=raw_tracks()
    source,ports,model,movements,native_codes=build(args.output,data,args.j2_reference,args.sumo_bin)
    (args.output/'corridor_geometry_reference.json').write_text(json.dumps(
        dict(ports=ports,edges=model,observed_supported_movements=movements,trajectory_lane_coding=native_codes,
             junction_names=NAMES),ensure_ascii=False,indent=2),encoding='utf-8')
