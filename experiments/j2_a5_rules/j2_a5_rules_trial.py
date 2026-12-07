"""Replay A5 and isolate the garage and north-left solid-line rules."""
import argparse
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

import pandas as pd


_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration'))

from j2_evaluator import ROOT, SCENE_FILES, dump


ARCHIVE = ROOT / 'outputs/experiments/j2_checkpoint_trials/sim/_diag_plan_a'
VARIANTS = ('baseline', 'garage', 'solid', 'both')


def source_for(seed):
    return ARCHIVE / ('A5_arrival_throat275' if seed == 42 else f'A5_arrival_throat275_seed{seed}')


def run(output, variant, seed, late_rule=None, gain=None, approach_speed=None, approach_lane='both'):
    source = source_for(seed)
    output.mkdir(parents=True)
    for name in (*SCENE_FILES, 'complete_cohort.rou.xml', 'post_entry_observed_trajectories.csv'):
        shutil.copyfile(source / name, output / name)
    net_file = output / 'diagnostic.net.xml'
    if variant in {'garage', 'both', 'solid'} or approach_speed is not None:
        net = ET.parse(net_file)
        if variant in {'garage', 'both'}:
            connections = [node for node in net.findall("./connection[@from='N_left_entry'][@to='N_mid']")
                           if node.get('fromLane') in {'3', '4'}]
            if len(connections) != 2:
                raise ValueError('Expected two north-left GAR connections')
            for node in connections:
                node.set('keepClear', 'false')
        if variant in {'solid', 'both'}:
            for lane, direction in [('N_mid_3', 'changeLeft'), ('N_mid_4', 'changeRight'),
                                    ('N_in_4', 'changeLeft'), ('N_in_5', 'changeRight')]:
                node = net.find(f".//lane[@id='{lane}']")
                if 'authority' in node.get('allow', '').split():
                    raise ValueError('Lane restriction assumes no authority vehicles')
                node.set(direction, 'authority')
        if approach_speed is not None:
            lanes = {'12': ('N_left_entry_3',), '11': ('N_left_entry_4',),
                     'both': ('N_left_entry_3','N_left_entry_4')}[approach_lane]
            for lane in lanes:
                net.find(f".//lane[@id='{lane}']").set('speed',str(approach_speed))
        net.write(net_file, encoding='utf-8', xml_declaration=True)
    cohort = pd.read_csv(source / 'complete_cohort.csv')
    left_turns = set(cohort.loc[cohort.approach.eq('N') & cohort.exit_side.eq('E'), 'trajectory'])
    restored = {node.get('id'): node.get('arrivalLane').rsplit('_', 1)[1]
                for node in ET.parse(source / 'tripinfo.xml').findall('tripinfo')
                if node.get('id') in left_turns}
    if set(restored) != left_turns or set(restored.values()) != {'1', '2'}:
        raise ValueError('Archived A5 departure reconstruction is incomplete')
    if gain is not None:
        route_file=output/'complete_cohort.rou.xml'
        routes=ET.parse(route_file)
        later=left_turns-set(cohort.loc[cohort.input_source.eq('initial_snapshot'),'trajectory'])
        for node in routes.findall('vType'):
            if node.get('id').removeprefix('type_') in later:
                node.set('lcSpeedGain',str(gain))
        routes.write(route_file,encoding='utf-8',xml_declaration=True)
    dump(output / 'restored_arrival_lanes.json', restored)
    meta = json.loads((source / 'manifest.json').read_text('utf-8'))
    for field in ('simulation_checks', 'video', 'artifacts_sha256'):
        meta.pop(field, None)
    meta['a5_rule_trial'] = {'variant': variant, 'seed': seed, 'source': str(source),
                            'late_rule':late_rule, 'north_left_speed_gain':gain,
                            'approach_speed_m_s':approach_speed,'approach_lane':approach_lane}
    dump(output / 'manifest.json', meta)
    sys.path.insert(0, str(ROOT / 'src/reconstruction/demand'))
    from initialize_observed import simulate_aligned
    simulate_aligned(signal_mode='absolute_timeline', seed=seed, directory=output,
                     require_complete=False, queue_checked_north=True,
                     initial_lane_anchors={'S1-174': 'S_in_4', 'S1-172': 'E_in_2'},
                     connector_entries=['S1-292'], arrival_lanes=restored,north_late_lane_rule=late_rule)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--variant', choices=VARIANTS, required=True)
    parser.add_argument('--seed', type=int, choices=(42, 43, 44), required=True)
    parser.add_argument('--late-rule',nargs=2,metavar=('Y','RULE'))
    parser.add_argument('--gain',type=float,choices=(.05,.1,.15,.2,.35,.65))
    parser.add_argument('--approach-speed',type=float,choices=(9.,10.5,12.))
    parser.add_argument('--approach-lane',choices=('11','12','both'),default='both')
    args = parser.parse_args()
    rule=(float(args.late_rule[0]),args.late_rule[1]) if args.late_rule else None
    run(args.output.resolve(), args.variant, args.seed,rule,args.gain,args.approach_speed,args.approach_lane)
