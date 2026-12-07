"""Reconstruct initial/boundary states once, then release each vehicle to SUMO.

No vehicle is tracked/forced after its one initial or entry state. Input audits
are obtained from the actual SUMO/TraCI state, not copied into the video alone.
"""
from pathlib import Path
import json, math, os, shutil, sys, xml.etree.ElementTree as ET
import pandas as pd
import numpy as np
SCRIPT_DIR=Path(__file__).resolve().parent
ROOT=SCRIPT_DIR.parents[2]
sys.path.insert(0,str(ROOT/'src/simulation'))
import make_comparison as core

HERE=ROOT/'outputs/archive/south_only/sim'
SUMO_TOOLS=Path(shutil.which('sumo')).resolve().parents[1]/'tools'
sys.path.insert(0,str(SUMO_TOOLS))
import traci

def distance(point,shape):
    q=np.asarray(point);p=np.asarray(shape)
    a=p[:-1];v=p[1:]-a;den=np.sum(v*v,axis=1)
    f=np.clip(np.sum((q-a)*v,axis=1)/np.maximum(den,1e-12),0,1)
    return float(np.min(np.linalg.norm(q-a-f[:,None]*v,axis=1)))

def lane_position(point, shape, lane_length):
    p=np.asarray(shape)
    segments=np.diff(p,axis=0)
    lengths=np.linalg.norm(segments,axis=1)
    rel=np.asarray(point)-p[:-1]
    fractions=np.clip(np.sum(rel*segments,axis=1)/np.maximum(lengths**2,1e-12),0,1)
    nearest=int(np.argmin(np.linalg.norm(rel-fractions[:,None]*segments,axis=1)))
    return float((lengths[:nearest].sum()+fractions[nearest]*lengths[nearest])*lane_length/lengths.sum())

def simulate_aligned(signal_mode='baseline', seed=42, simulation_end_s=900, require_complete=True,
                     directory=None, initial_lane_anchors=None, queue_checked_north=False,
                     north_queue_use_emergency_decel=False, north_lane_preferences=None,
                     north_lane_preference_edge='N_mid', north_lane_preference_hold_s=6.,
                     north_arrival_floor=None, connector_entries=(), arrival_lanes=None,
                     north_late_lane_rule=None, queue_checked_west=False):
    directory=HERE if directory is None else Path(directory).resolve()
    initial_lane_anchors=initial_lane_anchors or {}
    cohort=pd.read_csv(directory/'complete_cohort.csv')
    arrival_lanes=dict(arrival_lanes or {})
    if arrival_lanes.keys()-set(cohort.trajectory):
        raise ValueError('Arrival lane overrides must identify input vehicles')
    pending_preferences=dict(north_lane_preferences or {})
    arrival_floor=dict(north_arrival_floor or {})
    connector_entries=set(connector_entries)
    lane_rule_applied=set()
    restore_lane_modes={}
    if north_late_lane_rule is not None:
        boundary, rule = north_late_lane_rule
        if not 147.4 < boundary <= 230 or rule not in {'hold', 'no_speed_gain'}:
            raise ValueError('Unsupported north-left lane rule')
        north_turns=set(cohort.loc[cohort.approach.eq('N') & cohort.exit_side.eq('E'),'trajectory'])
    left_turns=set(cohort.loc[cohort.approach.eq('N') & cohort.exit_side.eq('E')
                             & cohort.input_source.ne('initial_snapshot'),'trajectory']) if pending_preferences or arrival_floor else set()
    if pending_preferences.keys()-left_turns or set(pending_preferences.values())-{11,12}:
        raise ValueError('Lane preferences require non-initial north-left vehicles and lane 11 or 12')
    if arrival_floor.keys()-left_turns or any(not math.isfinite(t) or t<0 for t in arrival_floor.values()):
        raise ValueError('Invalid north-left arrival floor')
    if connector_entries and connector_entries-set(cohort.loc[cohort.input_source.eq('first_observed_inside')
                                                             & cohort.approach.isin(['E','W']),'trajectory']):
        raise ValueError('Connector entries must be side vehicles first observed inside')
    if north_lane_preference_edge not in {'N_left_entry','N_mid'}:
        raise ValueError('Unsupported north-left preference edge')
    issued_preferences=[]
    obs=pd.read_csv(directory/'observed_trajectories.csv')
    observations=obs.sort_values('global_time').groupby('trajectory')
    routes=ET.parse(directory/'complete_cohort.rou.xml').getroot()
    route_map={r.get('id')[6:]:r.get('edges').split() for r in routes.findall('route')}
    net=ET.parse(directory/'diagnostic.net.xml').getroot()
    turn_lanes={}
    connector_lanes={}
    west_outgoing={}
    for connection in net.findall('connection'):
        if connection.get('tl')=='J2':
            pair=(connection.get('from'),connection.get('to'))
            turn_lanes.setdefault(pair,set()).add(int(connection.get('fromLane')))
            connector_lanes.setdefault(pair,set()).add(connection.get('via'))
            if queue_checked_west and connection.get('from')=='W_in':
                lane='W_in_'+connection.get('fromLane')
                west_outgoing.setdefault(lane,set()).add(connection.get('via'))
    lanes=[]
    lane_lengths={}
    for e in net.findall('edge'):
        for lane in e.findall('lane'):
            lane_lengths[lane.get('id')]=float(lane.get('length'))
            lanes.append((e.get('id'),int(lane.get('index')),lane.get('id'),
                          [tuple(map(float,p.split(','))) for p in lane.get('shape').split()]))
    planned=[]
    north_depart_positions={}
    for v in cohort.itertuples():
        g=observations.get_group(v.trajectory)
        initial=bool(v.initial_at_083000)
        if initial:
            rows=g[g.global_time==core.T0]
            assert len(rows)==1,f'Missing exact t0 observation for {v.trajectory}'
            row=rows.iloc[0];tick=0
        else:
            row=g[g.global_time>=core.T0].iloc[0]
            tick=round((row.global_time-core.T0)/100)
            assert tick>=0
        choices=[z for z in lanes if z[0] in route_map[v.trajectory]]
        approach=getattr(v,'approach',None)
        side_entry=approach in ('E','W') and not initial
        if side_entry:
            inbound,outbound,*_=route_map[v.trajectory]
            compatible=turn_lanes[inbound,outbound]
            choices=[z for z in choices if z[0]==inbound and z[1] in compatible]
        hint=min(choices,key=lambda z:distance((row.x,row.y),z[3]))
        if queue_checked_north and not initial and approach=='N' and hint[0]=='N_top':
            north_depart_positions[v.trajectory]=lane_position((row.x,row.y),hint[3],lane_lengths[hint[2]])
        anchor=initial_lane_anchors.get(v.trajectory)
        if anchor is not None:
            matches=[lane for lane in choices if lane[2]==anchor]
            if not initial or row.v_vel*.3048>=.5 or len(matches)!=1:
                raise ValueError(f'Invalid stationary initial lane anchor for {v.trajectory}: {anchor}')
            hint=matches[0]
            route=route_map[v.trajectory]
            edge_index=route.index(hint[0])
            pair=tuple(route[edge_index:edge_index+2])
            if hint[1] not in turn_lanes.get(pair, ()):
                raise ValueError(f'Lane anchor must serve the route through J2: {anchor}')
        # Place late sightings upstream of the model stop line using SUMO's
        # normal gap checks. Keep the original observation as the demand request.
        queued=side_entry and (row.x-hint[3][-1][0])*(1 if approach=='W' else -1)>0
        if v.trajectory in connector_entries:
            via=connector_lanes[inbound,outbound]
            position=(row.x,row.y)
            downstream=[lane for lane in lanes if lane[2] in via]
            connector=min(downstream,key=lambda lane:distance(position,lane[3]))
            projected=lane_position(position,connector[3],lane_lengths[connector[2]])
            if not queued or projected<=0 or distance(position,connector[3])>2:
                raise ValueError(f'Observation does not support connector entry: {v.trajectory}')
            hint=connector
            queued=False
        source={'approach':v.approach,'input_source':v.input_source} if hasattr(v,'approach') else {}
        crossing=None if pd.isna(v.entry_time_s) else v.entry_time_s
        planned.append({'trajectory':v.trajectory,**source,'kind':'initial' if initial else 'entry',
            'tick':int(tick),'input_time_s':tick/10,'observed_crossing_s':crossing,
            'sampling_offset_s':0. if initial else (None if crossing is None else tick/10-crossing),
            'x':float(row.x),'y':float(row.y),'speed_m_s':float(row.v_vel*.3048),
            'angle_deg':float((90-math.degrees(row.heading))%360),
            'vehicle_class':v.sumo_vclass,'length_m':v.length_m,'width_m':v.width_m,
            'placement':'initial_lane_anchor' if anchor else 'checked_upstream' if queued else 'exact_snapshot',
            'requested_lane_position_m':lane_lengths[hint[2]]-(.5 if anchor else 5) if anchor or queued else None,
            'edge_hint':hint[0],'lane_hint':hint[1],'lane_hint_id':hint[2],
            'distance_to_lane_center_m':distance((row.x,row.y),hint[3])})
    core.dump_csv('input_states.csv',planned,directory)
    by_tick={}
    for z in planned:by_tick.setdefault(z['tick'],[]).append(z)
    initial_ids={z['trajectory'] for z in planned if z['kind']=='initial'}
    if not initial_lane_anchors.keys()<=initial_ids:
        raise ValueError('Lane anchors must reference initial vehicles')
    if (any(tick<0 or tick>=round(simulation_end_s*10) for tick in by_tick)
            or set(cohort.trajectory)!=route_map.keys() or len(set(cohort.trajectory))!=len(planned)):
        raise ValueError('Vehicle input must have unique routes and fall within the simulation horizon')
    cmd=[shutil.which('sumo'),'-c',str(directory/'comparison.sumocfg'),'--seed',str(seed),
        '--time-to-teleport','-1','--no-step-log','true','--precision','8',
        '--tripinfo-output',str(directory/'tripinfo.xml'),
        '--fcd-output',str(directory/'simulation.fcd.xml'),
        '--summary-output',str(directory/'summary.xml'),
        '--log',str(directory/'run.log')]
    traci.start(cmd,label='initial_aligned',stdout=None)
    con=traci.getConnection('initial_aligned')
    audits=[];arrived=set();collisions=[];teleports=[];inserted=set()
    pending={}
    try:
        # Preserve the assumed phase that the previous version had at 08:30.
        if signal_mode=='baseline':
            phases=con.trafficlight.getAllProgramLogics('J2')[0].phases
            elapsed=60%sum(p.duration for p in phases)
            for index,phase in enumerate(phases):
                if elapsed<phase.duration:
                    con.trafficlight.setPhase('J2',index)
                    con.trafficlight.setPhaseDuration('J2',phase.duration-elapsed)
                    break
                elapsed-=phase.duration
        elif signal_mode!='absolute_timeline':
            raise ValueError(signal_mode)
        signal_audit=[]
        capped=set()
        for tick in range(round(simulation_end_s*10)):
            signal_audit.append({'time_s':float(con.simulation.getTime()),
                                 'state':con.trafficlight.getRedYellowGreenState('J2'),
                                 'phase_index':con.trafficlight.getPhase('J2')})
            if north_late_lane_rule is not None:
                for ident in list(restore_lane_modes):
                    if con.vehicle.getRoadID(ident).startswith((':J2','J2_')):
                        con.vehicle.setLaneChangeMode(ident,restore_lane_modes.pop(ident))
                for lane in ('N_mid_3','N_mid_4','N_in_4','N_in_5'):
                    for ident in con.lane.getLastStepVehicleIDs(lane):
                        if ident in lane_rule_applied or ident not in north_turns:
                            continue
                        if con.vehicle.getPosition(ident)[1]>boundary:
                            continue
                        default=con.vehicle.getLaneChangeMode(ident)
                        mode=512 if rule=='hold' else default & ~(0b11<<4)
                        con.vehicle.setLaneChangeMode(ident,mode)
                        lane_rule_applied.add(ident)
                        restore_lane_modes[ident]=default
            if arrival_floor:
                for ident in con.edge.getLastStepVehicleIDs('N_top'):
                    release=arrival_floor.get(ident)
                    if release is None:
                        continue
                    remaining=release-tick/10
                    if remaining<=0:
                        if ident in capped:
                            con.vehicle.setSpeed(ident,-1)
                            capped.remove(ident)
                        arrival_floor.pop(ident)
                        continue
                    y=con.vehicle.getPosition(ident)[1]
                    if y<=280:
                        cap=max(0.,(y-240.-.05)/remaining)
                        con.vehicle.setSpeed(ident,min(cap,con.vehicle.getAllowedSpeed(ident)))
                        capped.add(ident)
            if pending_preferences:
                for ident in con.edge.getLastStepVehicleIDs(north_lane_preference_edge):
                    if ident not in pending_preferences:
                        continue
                    target=15-pending_preferences[ident]
                    current_lane=con.vehicle.getLaneIndex(ident)
                    if abs(target-current_lane)>1:
                        continue
                    if current_lane!=target and not con.vehicle.couldChangeLane(ident,target-current_lane):
                        continue
                    con.vehicle.changeLane(ident,target,north_lane_preference_hold_s)
                    issued_preferences.append({'trajectory':ident,'time_s':tick/10,'edge':north_lane_preference_edge,
                                               'from_lane_index':current_lane,'target_lane_index':target})
                    pending_preferences.pop(ident)
            fresh=by_tick.get(tick,[])
            release_factors={}
            added=[]
            for z in fresh:
                ident=z['trajectory']
                arrival={'arrivalLane':str(arrival_lanes[ident])} if ident in arrival_lanes else {}
                if (queue_checked_west and z.get('approach')=='W' and
                        z.get('input_source')=='first_observed_inside' and z['placement']=='exact_snapshot'):
                    lane=z['lane_hint_id']
                    nearby={k for edge_lane in {lane,*west_outgoing.get(lane,())}
                            for k in con.lane.getLastStepVehicleIDs(edge_lane)}
                    typ='type_'+ident
                    gap=con.vehicletype.getMinGap(typ)
                    decel=con.vehicletype.getDecel(typ)
                    speed=z['speed_m_s']
                    for k in nearby:
                        x=con.vehicle.getPosition(k)[0]
                        if x<z['x']:
                            continue
                        leader_speed=con.vehicle.getSpeed(k)
                        required=gap+max(0.,speed**2-leader_speed**2)/(2*decel)
                        if x-con.vehicle.getLength(k)-z['x']<required:
                            z['placement']='checked_upstream'
                            z['requested_lane_position_m']=lane_lengths[lane]-5
                            break
                if ident in north_depart_positions:
                    lane=z['lane_hint_id']
                    pos=north_depart_positions[ident]
                    front=con.lane.getLastStepVehicleIDs(lane)
                    neighbors=[(con.vehicle.getLanePosition(k),con.vehicle.getLength(k),con.vehicle.getSpeed(k))
                               for k in front]
                    neighbors.extend((p,length,speed) for name,p,length,speed in added if name==lane)
                    min_gap=con.vehicletype.getMinGap('type_'+ident)
                    decel=(con.vehicletype.getEmergencyDecel if north_queue_use_emergency_decel
                           else con.vehicletype.getDecel)('type_'+ident)
                    speed=z['speed_m_s']
                    if any(
                        (p>=pos and p-length-pos<min_gap+max(0,speed**2-v**2)/(2*decel))
                        or (p<pos and pos-z['length_m']-p<min_gap)
                        for p,length,v in neighbors
                    ):
                        z['placement']='checked_upstream'
                        z['requested_lane_position_m']=pos
                    else:
                        added.append((lane,pos,z['length_m'],speed))
                if z['placement']=='checked_upstream':
                    con.vehicle.add(ident,'route_'+ident,typeID='type_'+ident,depart='now',
                        departLane=str(z['lane_hint']),departPos=str(z['requested_lane_position_m']),
                        departSpeed='max',**arrival)
                    pending[ident]=z
                    continue
                # Allow the measured one-time input speed even when above the
                # placeholder lane limit; restore the model factor immediately.
                release_factors[ident]=con.vehicletype.getSpeedFactor('type_'+ident)
                con.vehicletype.setSpeedFactor('type_'+ident,max(release_factors[ident],z['speed_m_s']/13.89+1e-6))
                con.vehicle.add(ident,'route_'+ident,typeID='type_'+ident,
                    depart='now',departLane='0',departPos='0',
                    departSpeed=str(z['speed_m_s']),**arrival)
                if z['placement']=='initial_lane_anchor':
                    con.vehicle.moveTo(ident,z['lane_hint_id'],z['requested_lane_position_m'])
                else:
                    con.vehicle.moveToXY(ident,z['edge_hint'],z['lane_hint'],z['x'],z['y'],
                        angle=z['angle_deg'],keepRoute=3,matchThreshold=5)
                con.vehicle.setPreviousSpeed(ident,z['speed_m_s'])
                con.vehicle.setSpeed(ident,z['speed_m_s'])
            try:
                con.simulationStep()
            except traci.exceptions.FatalTraCIError as error:
                raise RuntimeError(
                    f'SUMO disconnected at {tick/10:.1f}s, new inputs: {[z["trajectory"] for z in fresh]}'
                ) from error
            current=set(con.vehicle.getIDList())
            for ident in list(capped):
                if ident not in current or con.vehicle.getRoadID(ident)!='N_top':
                    if ident in current:
                        con.vehicle.setSpeed(ident,-1)
                    capped.remove(ident)
                    arrival_floor.pop(ident)
            if tick==0:assert current==initial_ids,(current,initial_ids)
            ready=[z for z in fresh if z['placement']!='checked_upstream']
            ready.extend(pending.pop(ident) for ident in con.simulation.getDepartedIDList() if ident in pending)
            for z in ready:
                ident=z['trajectory'];assert ident in current,ident
                x,y=con.vehicle.getPosition(ident);v=con.vehicle.getSpeed(ident)
                row={**z,'actual_x':x,'actual_y':y,'actual_speed_m_s':v,
                    'actual_input_time_s':tick/10,'insertion_delay_s':(tick-z['tick'])/10,
                    'position_error_m':math.hypot(x-z['x'],y-z['y']),
                    'speed_error_m_s':abs(v-z['speed_m_s']),
                    'actual_vehicle_class':con.vehicle.getVehicleClass(ident),
                    'actual_length_m':con.vehicle.getLength(ident),'actual_width_m':con.vehicle.getWidth(ident),
                    'angle_error_deg':abs((con.vehicle.getAngle(ident)-z['angle_deg']+180)%360-180),
                    'actual_lane':con.vehicle.getLaneID(ident)}
                audits.append(row)
                inserted.add(ident)
                assert row['actual_lane'],row
                assert row['actual_vehicle_class']==z['vehicle_class']
                assert abs(row['actual_length_m']-z['length_m'])<1e-6
                assert abs(row['actual_width_m']-z['width_m'])<1e-6
                if z['placement']=='exact_snapshot':
                    assert row['position_error_m']<1e-6,row
                    assert row['angle_error_deg']<1e-6,row
                    if ident in connector_entries:
                        assert row['actual_lane']==z['lane_hint_id'],row
                if z['placement']=='initial_lane_anchor':
                    assert row['actual_lane']==z['lane_hint_id'],row
                if z['placement']!='checked_upstream':
                    assert row['speed_error_m_s']<1e-6,row
                    # Subsequent acceleration/braking/lane changes are normal SUMO.
                    con.vehicle.setSpeed(ident,-1)
                    con.vehicle.setSpeedFactor(ident,release_factors[ident])
                    con.vehicletype.setSpeedFactor('type_'+ident,release_factors[ident])
                row['released_speed_factor']=con.vehicle.getSpeedFactor(ident)
                row['actual_tau_s']=con.vehicletype.getTau('type_'+ident)
                row['actual_min_gap_m']=con.vehicletype.getMinGap('type_'+ident)
                row['actual_accel_m_s2']=con.vehicletype.getAccel('type_'+ident)
            collisions += [(tick/10,x) for x in con.simulation.getCollidingVehiclesIDList()]
            teleports += [(tick/10,x) for x in con.simulation.getStartingTeleportIDList()]
            arrived.update(con.simulation.getArrivedIDList())
            if inserted==set(cohort.trajectory) and len(arrived)==len(cohort):break
        assert inserted==set(cohort.trajectory),f'Uninserted: {set(cohort.trajectory)-inserted}'
        if require_complete:
            assert arrived==set(cohort.trajectory),f'Unfinished: {set(cohort.trajectory)-arrived}'
    finally:con.close()
    if queue_checked_north:
        core.dump_csv('input_states.csv',planned,directory)
    core.dump_csv('input_state_audit.csv',audits,directory)
    core.dump_csv('actual_signal_states.csv',signal_audit,directory)
    if issued_preferences:
        core.dump_csv('north_lane_requests.csv',issued_preferences,directory)
    meta=json.loads((directory/'manifest.json').read_text('utf-8'))
    exact=[row for row in audits if row['placement']=='exact_snapshot']
    checked=[row for row in audits if row['placement']=='checked_upstream']
    check={'method':'Observed request times; exact snapshot or checked upstream insertion',
        'initial_observed_ids':sorted(initial_ids),'initial_simulated_ids':sorted(initial_ids),
        'initial_count':len(initial_ids),'input_vehicles':len(inserted),'completed':len(arrived),
        'max_input_position_error_m':max((z['position_error_m'] for z in exact),default=None),
        'max_input_speed_error_m_s':max((z['speed_error_m_s'] for z in exact),default=None),
        'max_input_angle_error_deg':max((z['angle_error_deg'] for z in exact),default=None),
        'exact_snapshot_count':len(exact),'checked_upstream_count':len(checked),
        'max_checked_insertion_delay_s':max((z['insertion_delay_s'] for z in checked),default=None),
        'unfinished_route_ids':sorted(inserted-arrived),
        'vehicle_classes_and_dimensions_match':True,
        'max_entry_sampling_offset_s':max((z['sampling_offset_s'] for z in planned if z['sampling_offset_s'] is not None),default=None),
        'collision_events':collisions,'teleport_events':teleports,'command':cmd,
        'force_times_per_vehicle':1 if not checked else {'exact_snapshot':1,'checked_upstream':0},
        'speed_override_after_input':False,
        'last_step_time_s':tick/10,
        'seed':seed,'simulation_end_s':simulation_end_s,
        'released_speed_factors':sorted(set(z['released_speed_factor'] for z in audits))}
    meta['simulation_checks']=check
    if north_late_lane_rule is not None:
        check['north_late_lane_rule_applied']=len(lane_rule_applied)
    if initial_lane_anchors:
        anchored=[row for row in audits if row['placement']=='initial_lane_anchor']
        check['initial_lane_anchors']=initial_lane_anchors
        check['initial_lane_anchor_count']=len(anchored)
        check['max_initial_lane_anchor_shift_m']=max(row['position_error_m'] for row in anchored)
        check['force_times_per_vehicle']={'exact_snapshot':1,'checked_upstream':0,'initial_lane_anchor':1}
    if queue_checked_north:
        check['north_queue_checked_ids']=[row['trajectory'] for row in checked if row.get('approach')=='N']
    (directory/'manifest.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
    if require_complete:assert not collisions and not teleports,check
    # Verify physical FCD first frame, not only the renderer's initial panel.
    with (directory/'simulation.fcd.xml').open('rb') as stream:
        first=next(element for _,element in ET.iterparse(stream) if element.tag=='timestep')
    assert float(first.get('time'))==0
    fids={v.get('id') for v in first.findall('vehicle')};assert fids==initial_ids
    initial_audits={z['trajectory']:z for z in audits if z['kind']=='initial'}
    for v in first.findall('vehicle'):
        z=initial_audits[v.get('id')]
        assert math.hypot(float(v.get('x'))-z['actual_x'],float(v.get('y'))-z['actual_y'])<1e-6
        assert abs(float(v.get('speed'))-z['speed_m_s'])<1e-6
    rows=[{'trajectory':v.get('id'),'actual_depart_s':float(v.get('depart')),
        'depart_delay_s':float(v.get('departDelay')),'route_arrival_s':float(v.get('arrival')),
        'route_duration_s':float(v.get('duration')),'time_loss_s':float(v.get('timeLoss'))}
        for v in ET.parse(directory/'tripinfo.xml').getroot().findall('tripinfo')]
    core.dump_csv('simulation_departures.csv',rows,directory)
    print('Aligned simulation:',json.dumps(check,ensure_ascii=False),flush=True)

if __name__=='__main__':simulate_aligned()
