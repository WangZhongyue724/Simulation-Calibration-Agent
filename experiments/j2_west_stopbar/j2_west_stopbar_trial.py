"""Rebuild the west stop bar from the historical aerial image on the A5 scenario."""
import argparse
import json
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET


_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration'))
sys.path.insert(0, str(_REPO / 'experiments/j2_a5_rules'))

from j2_a5_rules_trial import source_for
from j2_evaluator import ROOT, SCENE_FILES, dump


STOP_BAR = ((-21.1, 115.4), (-23.2, 125.0))
WINDOW = ROOT/'outputs/archive/j2_a5_window/sim'


def run(output, seed, garage_lanes=()):
    source = WINDOW/f'g1_{seed}'
    output.mkdir(parents=True)
    for name in (*SCENE_FILES,'complete_cohort.rou.xml','post_entry_observed_trajectories.csv',
                 'restored_arrival_lanes.json'):
        shutil.copyfile(source/name,output/name)
    plain = output/'network_sources'
    shutil.copytree(source_for(42)/'network_sources',plain)
    nodes = ET.parse(plain/'nodes.nod.xml')
    junction = nodes.find("./node[@id='J2']")
    # The closing polygon segment is the west approach. Insert the aerial
    # stop-bar alignment while preserving the adjacent crossing endpoints.
    points = junction.get('shape').split()
    if points[0]!='-24.5,110' or points[-1]!='-25,128':
        raise ValueError('Unexpected west boundary in A5')
    points.extend(f'{x:g},{y:g}' for x,y in reversed(STOP_BAR))
    junction.set('shape',' '.join(points))
    nodes.write(plain/'nodes.nod.xml',encoding='utf-8',xml_declaration=True)
    subprocess.run([shutil.which('netconvert') or 'netconvert','--node-files',str(plain/'nodes.nod.xml'),
                    '--edge-files',str(plain/'edges.edg.xml'),'--connection-files',str(plain/'connections.con.xml'),
                    '--tllogic-files',str(ROOT/'configs/network/j2.tll.xml'),
                    '--output-file',str(output/'diagnostic.net.xml'),'--offset.disable-normalization','true',
                    '--no-turnarounds','true','--junctions.corner-detail','8'],check=True,capture_output=True,text=True)
    new = ET.parse(output/'diagnostic.net.xml')
    old = ET.parse(source/'diagnostic.net.xml')
    for raw_lane in garage_lanes:
        index=str(15-raw_lane)
        link=new.find(f"./connection[@from='N_left_entry'][@to='N_mid'][@fromLane='{index}'][@toLane='{index}']")
        if link is None:
            raise ValueError(f'Missing GAR connection for observed lane {raw_lane}')
        link.set('keepClear','false')
    fields = ('from','to','fromLane','toLane','linkIndex')
    def keys(tree):
        return sorted(tuple(node.get(field) for field in fields)
                      for node in tree.findall("./connection[@tl='J2']"))
    if keys(new)!=keys(old):
        raise ValueError('J2 signal link mapping changed')
    logic = new.find("./tlLogic[@id='J2']")
    index = list(new.getroot()).index(logic)
    new.getroot().remove(logic)
    new.getroot().insert(index,old.find("./tlLogic[@id='J2']"))
    new.write(output/'diagnostic.net.xml',encoding='utf-8',xml_declaration=True)
    meta=json.loads((source/'manifest.json').read_text('utf-8'))
    for key in ('video','artifacts_sha256','simulation_checks'):
        meta.pop(key,None)
    meta['west_stopbar_trial']={'basis':'registered historical aerial image','points':STOP_BAR,
                              'checked_west_entry':True}
    if garage_lanes:
        meta['garage_observed_queue_lanes']=list(garage_lanes)
    dump(output/'manifest.json',meta)
    sys.path.insert(0,str(ROOT/'src/reconstruction/demand'))
    from initialize_observed import simulate_aligned
    lanes=json.loads((output/'restored_arrival_lanes.json').read_text('utf-8'))
    simulate_aligned(signal_mode='absolute_timeline',seed=seed,directory=output,require_complete=False,
                     queue_checked_north=True,initial_lane_anchors={'S1-174':'S_in_4','S1-172':'E_in_2'},
                     connector_entries=['S1-292'],arrival_lanes=lanes,queue_checked_west=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--seed',type=int,choices=(42,43,44),default=42)
    parser.add_argument('--garage-lanes',nargs='+',type=int,choices=(11,12),default=())
    args=parser.parse_args()
    run(args.output.resolve(),args.seed,args.garage_lanes)
