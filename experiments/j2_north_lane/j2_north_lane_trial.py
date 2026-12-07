"""Compare safe lane-choice requests on the shared north-left approach."""
import argparse
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

import pandas as pd


_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration'))

from j2_evaluator import ROOT, SCENE_FILES, crossing, dump, gate, protocol, read_simulation, trajectory_groups


def run(destination, edge, hold, seed, detection, speed_gain, keep_right, throat, arrivals, east,
        arrival_min_early, garage_queue):
    _, reference = protocol()
    destination.mkdir(parents=True)
    for filename in (*SCENE_FILES, 'complete_cohort.rou.xml','post_entry_observed_trajectories.csv'):
        shutil.copyfile(reference/filename,destination/filename)
    if throat is not None:
        from build_north_queue_revision import prepare
        scratch=destination/'geometry'
        prepare(scratch,True,False,throat,310,None)
        redesigned=ET.parse(scratch/'diagnostic.net.xml')
        current=ET.parse(reference/'diagnostic.net.xml')
        root=redesigned.getroot()
        logic=root.find("./tlLogic[@id='J2']")
        index=list(root).index(logic)
        root.remove(logic)
        root.insert(index,current.find("./tlLogic[@id='J2']"))
        redesigned.write(destination/'diagnostic.net.xml',encoding='utf-8',xml_declaration=True)
    if garage_queue:
        net_path=destination/'diagnostic.net.xml'
        net=ET.parse(net_path)
        connections=[node for node in net.findall("./connection[@from='N_left_entry'][@to='N_mid']")
                     if node.get('fromLane') in {'3','4'}]
        if len(connections)!=2:
            raise ValueError('Expected two north-left connections through GAR')
        for node in connections:
            node.set('keepClear','false')
        net.write(net_path,encoding='utf-8',xml_declaration=True)
    cohort=pd.read_csv(reference/'complete_cohort.csv')
    left=set(cohort.loc[cohort.approach.eq('N') & cohort.exit_side.eq('E')
                        & cohort.input_source.ne('initial_snapshot'),'trajectory'])
    observations=pd.read_csv(reference/'post_entry_observed_trajectories.csv')
    floor={}
    if arrivals:
        arrivals_data=observations[observations.trajectory.isin(left)].copy()
        time_origin=json.loads((reference/'manifest.json').read_text('utf-8'))['simulation_time_origin_unix_ms']
        arrivals_data['t']=(arrivals_data.global_time-time_origin)/1000
        section=gate(['y',240,-1,-30,2])
        for ident, samples in arrivals_data.sort_values('t').groupby('trajectory'):
            event=crossing(samples,section)
            if event is not None:
                floor[ident]=event
        if arrival_min_early:
            initials=set(cohort.loc[cohort.input_source.eq('initial_snapshot'),'trajectory'])
            simulated=read_simulation(reference/'simulation.fcd.xml',.1,initials)
            groups=trajectory_groups(simulated[simulated.trajectory.isin(floor)])
            relevant={}
            for ident,event in floor.items():
                baseline=crossing(groups[ident],section)
                if baseline is not None and event-baseline>=arrival_min_early:
                    relevant[ident]=event
            floor=relevant
        pd.Series(floor,name='earliest_y240_s').rename_axis('trajectory').to_csv(destination/'north_arrival_floor.csv')
    min_y,max_y=(217,240) if detection=='entry' else (195,217)
    tagged=observations[observations.trajectory.isin(left)&observations.y.between(min_y,max_y)
                        & observations.lane_id.isin([11,12])]
    preferred=tagged.groupby('trajectory').lane_id.agg(lambda sample:int(sample.mode().iloc[0]))
    if detection=='none':
        preferred=preferred.iloc[:0]
    preferred.rename('observed_lane').to_csv(destination/'north_lane_preferences.csv')
    if speed_gain is not None or keep_right is not None:
        routes=ET.parse(destination/'complete_cohort.rou.xml')
        for entry in routes.findall('vType'):
            if entry.get('id').removeprefix('type_') not in left:
                continue
            if speed_gain is not None:
                entry.set('lcSpeedGain', str(speed_gain))
            if keep_right is not None:
                entry.set('lcKeepRight', str(keep_right))
        routes.write(destination/'complete_cohort.rou.xml',encoding='utf-8',xml_declaration=True)
    meta=json.loads((reference/'manifest.json').read_text('utf-8'))
    for field in ('video','simulation_checks','artifacts_sha256'):
        meta.pop(field,None)
    meta['north_lane_trial']={'detected_y_range_m':None if detection=='none' else [min_y,max_y],
                             'edge':edge,'hold_s':hold,'assigned_from_observation':len(preferred),
                             'lcSpeedGain':speed_gain,'lcKeepRight':keep_right,'north_bay_start_y_m':throat}
    if arrivals:
        meta['north_lane_trial']['observed_arrival_floor_count']=len(floor)
        meta['north_lane_trial']['arrival_min_early_s']=arrival_min_early
    if east:
        meta['connector_entries']=['S1-292']
    if garage_queue:
        meta['north_lane_trial']['garage_queue_allowed']=True
    dump(destination/'manifest.json',meta)
    sys.path.insert(0,str(ROOT/'src/reconstruction/demand'))
    from initialize_observed import simulate_aligned
    simulate_aligned(signal_mode='absolute_timeline',seed=seed,directory=destination,require_complete=False,
                     queue_checked_north=True,initial_lane_anchors={'S1-174':'S_in_4','S1-172':'E_in_2'},
                     north_lane_preferences=preferred.to_dict(),north_lane_preference_edge=edge,
                     north_lane_preference_hold_s=hold,north_arrival_floor=floor,
                     connector_entries=['S1-292'] if east else ())


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--edge',choices=('N_mid','N_left_entry'),default='N_mid')
    parser.add_argument('--hold',type=float,default=6.)
    parser.add_argument('--detection',choices=('entry','storage','none'),default='entry')
    parser.add_argument('--speed-gain',type=float)
    parser.add_argument('--keep-right',type=float,choices=(0.,.5,2.,3.))
    parser.add_argument('--throat',type=int,choices=(250,255,260))
    parser.add_argument('--observed-arrivals',action='store_true')
    parser.add_argument('--arrival-min-early',type=float,choices=(0.,20.,35.,45.),default=0.)
    parser.add_argument('--east-connector',action='store_true')
    parser.add_argument('--garage-queue',action='store_true')
    parser.add_argument('--seed',type=int,default=42)
    args=parser.parse_args()
    if not 0<args.hold<=20:
        parser.error('hold must be in (0,20] seconds')
    if args.speed_gain is not None and not 0<=args.speed_gain<=1:
        parser.error('speed gain must be in [0,1]')
    run(args.output,args.edge,args.hold,args.seed,args.detection,args.speed_gain,args.keep_right,args.throat,
        args.observed_arrivals,args.east_connector,args.arrival_min_early,args.garage_queue)
