"""Isolated J2 repair trials for the first northbound clearance and lane motion."""
import argparse
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

import pandas as pd


_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration'))

from j2_evaluator import ORIGINAL_PROTOCOL, ROOT, SCENE_FILES, dump, protocol
import json


def prepare(output, shift, duration, speed_gain, initial_gap, approach_speed_gain):
    _, reference = protocol(ORIGINAL_PROTOCOL)
    output.mkdir(parents=True)
    for name in (*SCENE_FILES, 'complete_cohort.rou.xml', 'post_entry_observed_trajectories.csv'):
        shutil.copyfile(reference/name, output/name)
    meta = json.loads((reference/'manifest.json').read_text('utf-8'))
    for key in ('video', 'simulation_checks', 'artifacts_sha256'):
        meta.pop(key, None)
    if shift:
        timeline = pd.read_csv(output/'candidate_tls_timeline.csv')
        j = timeline.index[timeline.start_s.eq(95.)].item()
        green, yellow, clearance = [timeline.at[k,'state'] for k in (j-1,j,j+1)]
        if green[:4] != 'gGGG' or yellow[:4] != 'yyyy' or set(clearance) != {'r'}:
            raise ValueError('Unexpected first north-through clearance')
        if timeline.at[j+1,'end_s']-timeline.at[j+1,'start_s']-shift < 1.5-1e-7:
            raise ValueError('Insufficient all-red clearance')
        # Keep the south interval unchanged. Extend north green and shift only
        # north yellow, using existing all-red slack before the next barrier.
        changes = [(95., 'gGGG'+yellow[4:]), (95.+shift, yellow),
                   (98.9, 'yyyy'+clearance[4:]), (98.9+shift, clearance)]
        starts = dict(zip(timeline.start_s,timeline.state))
        starts.update(changes)
        times = sorted(starts)
        table = pd.DataFrame({'start_s': times, 'end_s': times[1:]+[timeline.end_s.iloc[-1]],
                              'state': [starts[t] for t in times]})
        table.to_csv(output/'candidate_tls_timeline.csv', index=False, float_format='%.7f')
        net = ET.parse(output/'diagnostic.net.xml')
        logic = net.find("./tlLogic[@id='J2']")
        for phase in list(logic):
            logic.remove(phase)
        for row in table.itertuples():
            ET.SubElement(logic,'phase',duration=f'{row.end_s-row.start_s:.7f}',state=row.state)
        ET.indent(net, space='  ')
        net.write(output/'diagnostic.net.xml', encoding='utf-8', xml_declaration=True)
    if duration:
        config = ET.parse(output/'comparison.sumocfg')
        ET.SubElement(ET.SubElement(config.getroot(), 'processing'), 'lanechange.duration',
                      value=str(duration))
        config.write(output/'comparison.sumocfg', encoding='utf-8', xml_declaration=True)
    if speed_gain != 'default' or initial_gap is not None or approach_speed_gain is not None:
        cohort = pd.read_csv(output/'complete_cohort.csv')
        north = cohort.approach.eq('N')
        approach_ids = {'type_'+ident for ident in cohort.loc[north,'trajectory']}
        if speed_gain == 'initial':
            north &= cohort.input_source.eq('initial_snapshot')
        ids = {'type_'+ident for ident in cohort.loc[north,'trajectory']}
        routes = ET.parse(output/'complete_cohort.rou.xml')
        tight = {'type_S1-157', 'type_S1-171', 'type_S1-206'}
        for node in routes.findall('vType'):
            if approach_speed_gain is not None and node.get('id') in approach_ids:
                node.set('lcSpeedGain', str(approach_speed_gain))
            if speed_gain != 'default' and node.get('id') in ids:
                node.set('lcSpeedGain', '0')
            if initial_gap is not None and node.get('id') in tight:
                node.set('minGap', str(initial_gap))
        routes.write(output/'complete_cohort.rou.xml', encoding='utf-8', xml_declaration=True)
    meta['repair_trial'] = {'north_first_clearance_shift_s':shift,'lane_change_duration_s':duration,
                            'north_speed_gain_scope':speed_gain,'initial_gap_m':initial_gap}
    if approach_speed_gain is not None:
        meta['repair_trial']['north_approach_speed_gain'] = approach_speed_gain
    dump(output/'manifest.json', meta)
    return meta


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--shift', type=float, choices=(0.,1.,1.5), default=0.)
    parser.add_argument('--duration', type=float, choices=(0.,.6,1.,1.5), default=0.)
    parser.add_argument('--speed-gain', choices=('default','initial','north'), default='default')
    parser.add_argument('--initial-gap', type=float, choices=(.5,1.,1.5))
    parser.add_argument('--approach-speed-gain', type=float, choices=(.25,.5,.75))
    parser.add_argument('--seed', type=int, default=42)
    args=parser.parse_args()
    prepare(args.output,args.shift,args.duration,args.speed_gain,args.initial_gap,args.approach_speed_gain)
    sys.path.insert(0,str(ROOT/'src/reconstruction/demand'))
    from initialize_observed import simulate_aligned
    simulate_aligned(signal_mode='absolute_timeline',seed=args.seed,directory=args.output,
                     require_complete=False,queue_checked_north=True,
                     initial_lane_anchors={'S1-174':'S_in_4','S1-172':'E_in_2'})
