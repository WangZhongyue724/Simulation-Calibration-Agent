"""Score the four A5 variants and compare the target red queue and release pair."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import pandas as pd

import sys

_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration'))

from j2_a5_rules_trial import VARIANTS, source_for
from j2_evaluator import (ROOT, crossing, evaluate_samples, extract_exits, gate, protocol,
                          read_simulation, trajectory_groups)


CAMERA_TIME = 129.2
THIRD_RED_END = 244.6
LEFT_LANES = {'N_left_entry_3': 12, 'N_left_entry_4': 11, ':GAR_4_0': 12, ':GAR_4_1': 11,
              'N_mid_3': 12, 'N_mid_4': 11, ':N_BAY_0_3': 12, ':N_BAY_0_4': 11,
              'N_in_4': 12, 'N_in_5': 11}


def validate_network(archived, tested, variant, approach_speed=None, approach_lane='both'):
    reference = ET.parse(archived).getroot()
    net = ET.parse(tested).getroot()
    if approach_speed is not None:
        lanes = {'12': ('N_left_entry_3',), '11': ('N_left_entry_4',),
                 'both': ('N_left_entry_3','N_left_entry_4')}[approach_lane]
        for lane in lanes:
            node=net.find(f".//lane[@id='{lane}']")
            if node.get('speed')!=str(approach_speed):
                raise ValueError('Unapplied approach speed')
            node.set('speed',reference.find(f".//lane[@id='{lane}']").get('speed'))
    if variant in {'garage', 'both'}:
        connections = [node for node in net.findall("./connection[@from='N_left_entry'][@to='N_mid']")
                       if node.get('fromLane') in {'3', '4'}]
        if len(connections) != 2 or any(node.attrib.pop('keepClear', None) != 'false' for node in connections):
            raise ValueError('Unapplied GAR change')
    if variant in {'solid', 'both'}:
        for lane, direction in [('N_mid_3', 'changeLeft'), ('N_mid_4', 'changeRight'),
                                ('N_in_4', 'changeLeft'), ('N_in_5', 'changeRight')]:
            if net.find(f".//lane[@id='{lane}']").attrib.pop(direction, None) != 'authority':
                raise ValueError('Unapplied lane restriction')

    def signature(node):
        return node.tag, sorted(node.attrib.items()), tuple(map(signature, node))

    if signature(reference) != signature(net):
        raise ValueError('Additional geometry or signal edits detected')


def frame(samples, time, ids, low, high):
    return samples[samples.t.eq(time) & samples.y.between(low, high)
                   & samples.speed.lt(.5) & samples.trajectory.isin(ids)]


def queue_at(samples, time, ids):
    rows = frame(samples, time, ids, 147.4, 275.)
    return tuple(int(rows.lane.eq(lane).sum()) for lane in (11, 12))


def validate_routes(source, run, gain, left):
    a=ET.parse(source/'complete_cohort.rou.xml').getroot()
    b=ET.parse(run/'complete_cohort.rou.xml').getroot()
    if gain is not None:
        for node in b.findall('vType'):
            if node.get('id').removeprefix('type_') in left:
                if node.attrib.pop('lcSpeedGain',None)!=str(gain):
                    raise ValueError('Unapplied north-left speed-gain change')
    def token(node):
        return node.tag, sorted(node.attrib.items()), tuple(map(token,node))
    if token(a)!=token(b):
        raise ValueError('Additional route or vehicle changes detected')


def evaluate(root, output, cases=VARIANTS, seeds=(42,43,44), baseline_root=None):
    rules, _ = protocol()
    reference = source_for(42)
    cohort = pd.read_csv(reference / 'complete_cohort.csv')
    left = set(cohort.loc[cohort.approach.eq('N') & cohort.exit_side.eq('E'), 'trajectory'])
    initial = set(cohort.loc[cohort.input_source.eq('initial_snapshot'), 'trajectory'])
    obs = pd.read_csv(reference / 'post_entry_observed_trajectories.csv').rename(columns={'lane_id': 'lane'})
    meta = json.loads((reference / 'manifest.json').read_text('utf-8'))
    obs['t'] = (obs.global_time - meta['simulation_time_origin_unix_ms'])/1000
    obs['speed'] = obs.v_vel*.3048
    obs_groups = trajectory_groups(obs)
    obs_exit = extract_exits(obs_groups, cohort, meta, rules['exit_horizon_s'])
    outlet = gate(['y', 147.4, -1, -25, 2])
    expected_queue = queue_at(obs, THIRD_RED_END, left)
    actual_gar = len(frame(obs, CAMERA_TIME, left, 217, 230))
    if expected_queue != (4, 15) or actual_gar != 2:
        raise ValueError('Observed comparison landmarks changed')
    rows, pair = [], []
    for seed in seeds:
        source = source_for(seed)
        archive_fcd = (source / 'simulation.fcd.xml').read_bytes().split(b'<fcd-export', 1)[1]
        expected = pd.read_csv(source / 'actual_signal_states.csv').set_index('time_s').state
        plan = pd.read_csv(source / 'input_states.csv').set_index('trajectory').sort_index()
        fields = [name for name in plan if name not in {'placement','requested_lane_position_m'}]
        for variant in cases:
            name = f'{variant}_{seed}'
            run = (baseline_root if variant=='baseline' and baseline_root else root) / name
            meta_run=json.loads((run/'manifest.json').read_text('utf-8'))
            settings=meta_run['a5_rule_trial']
            if variant == 'baseline':
                replay = (run / 'simulation.fcd.xml').read_bytes().split(b'<fcd-export', 1)[1]
                if replay != archive_fcd:
                    raise ValueError('Reconstructed arrival-lane settings did not reproduce archived A5')
            for field in ('complete_cohort.csv','candidate_tls_timeline.csv'):
                if (source / field).read_bytes() != (run / field).read_bytes():
                    raise ValueError(f'Fixed A5 input changed in {name}: {field}')
            validate_routes(source,run,settings.get('north_left_speed_gain'),left-initial)
            validate_network(source/'diagnostic.net.xml', run/'diagnostic.net.xml', settings['variant'],
                             settings.get('approach_speed_m_s'),settings.get('approach_lane','both'))
            check = meta_run['simulation_checks']
            actual = pd.read_csv(run/'actual_signal_states.csv').set_index('time_s').state
            common = actual.index.intersection(expected.index)
            if not len(common) or not actual.loc[common].equals(expected.loc[common]):
                raise ValueError(f'Applied signals changed in {name}')
            tested_plan = pd.read_csv(run/'input_states.csv').set_index('trajectory').sort_index()
            if not plan[fields].equals(tested_plan[fields]):
                raise ValueError(f'Observed arrival requests changed in {name}')
            row = dict(variant=variant, seed=seed, completed=check['completed'],
                       collisions=len(check['collision_events']), teleports=len(check['teleport_events']))
            rows.append(row)
            if row['completed'] != len(cohort) or row['collisions'] or row['teleports']:
                row['status'] = 'safety_fail'
                continue
            sim = read_simulation(run/'simulation.fcd.xml', rules['step_s'], initial)
            mapped = sim.assign(lane=sim.lane.map(LEFT_LANES))
            counts = queue_at(mapped, THIRD_RED_END, left)
            garage = frame(mapped, CAMERA_TIME, left, 217, 230)
            row.update(garage_stopped=len(garage), queue11=counts[0], queue12=counts[1],
                       third_queue_error=sum(abs(a-b) for a,b in zip(counts,expected_queue)))
            changes = sim.sort_values(['trajectory','t'])[['trajectory','lane']].copy()
            changes['previous'] = changes.groupby('trajectory').lane.shift()
            exchanges = sum(((changes.lane.eq(a) & changes.previous.eq(b))
                             | (changes.lane.eq(b) & changes.previous.eq(a))).sum()
                            for a,b in [('N_mid_3','N_mid_4'),('N_in_4','N_in_5')])
            row['storage_swaps'] = int(exchanges)
            if variant in {'solid','both'} and exchanges:
                raise ValueError(f'Storage restriction did not prevent direct lane swaps in {name}')
            target = sim[sim.trajectory.isin(['S1-446','S1-456'])].sort_values(['trajectory','t'])
            for ident, track in target.groupby('trajectory'):
                for mode, series in (('obs',obs_groups[ident]),('sim',track)):
                    t = crossing(series,outlet)
                    pair.append(dict(variant=variant,seed=seed,trajectory=ident,source=mode,stopline_s=t,
                                     near_gar_s=crossing(series,gate(['y',225.,-1,-30,2])),
                                     exit_s=obs_exit[ident] if mode=='obs' else crossing(series,gate(meta['gates']['E']['exit']))))
            detail = output / name
            detail.mkdir(exist_ok=True)
            try:
                metrics, diag = evaluate_samples(obs, sim, cohort, meta, rules, detail)
            except ValueError as exc:
                row.update(status='invalid_measurements', detail=str(exc))
                continue
            row.update(status='scored', **metrics, all_exit_mae_s=diag['all_exit_mae_s'],
                       left_exit_mae_s=diag['left_exit_mae_s'],
                       left_ge70=diag['left_early_70']+diag['left_late_70'])
            print(name, row['garage_stopped'], counts, round(row['left_exit_mae_s'], 3),
                  row['left_ge70'], flush=True)
    results = pd.DataFrame(rows)
    results.to_csv(output/'metrics.csv',index=False,float_format='%.4f')
    pairs = pd.DataFrame(pair).pivot(index=['variant','seed','trajectory'],columns='source')
    pairs.columns = ['_'.join(column) for column in pairs.columns]
    for field in ('stopline_s','exit_s','near_gar_s'):
        pairs[f'{field}_error'] = pairs[f'{field}_sim'] - pairs[f'{field}_obs']
    pairs.to_csv(output/'target_pair.csv',float_format='%.4f')
    print(results.round(3).to_string(index=False), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=Path, default=ROOT/'outputs/experiments/j2_a5_rules/sim')
    parser.add_argument('--output', type=Path, default=ROOT/'outputs/experiments/j2_a5_rules/eval')
    parser.add_argument('--cases', nargs='+', default=VARIANTS)
    parser.add_argument('--seeds', nargs='+', type=int, choices=(42,43,44), default=(42,43,44))
    parser.add_argument('--baseline-root',type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    evaluate(args.runs,args.output,args.cases,args.seeds,args.baseline_root)
