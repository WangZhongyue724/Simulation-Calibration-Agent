"""Replay the fixed scene with default behavior and evaluate against observations."""
import argparse
from collections import Counter
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import pandas as pd

from src.calibration.evaluation.evaluator import evaluate_run, load_protocol
from src.calibration.j2_evaluator import ROOT, SCENE_FILES, dump, sha
from src.calibration.param_search import simulate_worker

BASE = ROOT/'outputs/evaluation_validation/j2_gar00_keepclear_20261127/candidate'
FIXED = (*SCENE_FILES,'post_entry_observed_trajectories.csv','restored_arrival_lanes.json')
EXPLICIT_DEFAULTS = {'tau':'1','accel':'2.6','decel':'4.5','sigma':'0.5'}
BEHAVIOR_OVERRIDES = ('lcSpeedGain','jmDriveAfterYellowTime')


def run_seed(seed, output, base=BASE, parameters=None, signal_ref=None):
    source = base/f'seed{seed}'/'simulation'
    run = output/f'seed{seed}'/'simulation'
    run.mkdir(parents=True,exist_ok=False)
    for name in FIXED:
        shutil.copy2(source/name,run/name)
    profile = run.parent/'simulation_profile.json'
    shutil.copy2(source.parent/'simulation_profile.json',profile)
    scene = json.loads((source/'manifest.json').read_text('utf-8'))
    for key in ('artifacts_sha256','simulation_checks','video'):
        scene.pop(key,None)
    dump(run/'manifest.json',scene)
    name = 'complete_cohort.rou.xml'
    tree = ET.parse(source/name)
    types = tree.getroot().findall('vType')
    if not types:
        raise ValueError('Missing vehicle types in fixed demand')
    parameters = parameters or {}
    allowed = {'accel','tau','lcSpeedGain_N_to_S','lcSpeedGain_N_to_E'}
    if parameters.keys()-allowed:
        raise ValueError('Unsupported calibration parameter')
    removed = Counter()
    cohort = pd.read_csv(run/'complete_cohort.csv').set_index('trajectory')
    assignments = Counter()
    for vehicle in types:
        for k,v in EXPLICIT_DEFAULTS.items():
            vehicle.set(k,v)
        # Structural lane permissions and the initialization minGap values stay in the fixed scene.
        for key in BEHAVIOR_OVERRIDES:
            if vehicle.attrib.pop(key,None) is not None:
                removed[key] += 1
        if vehicle.get('vClass') != 'passenger':
            continue
        ident = vehicle.attrib['id'].removeprefix('type_')
        car = cohort.loc[ident]
        for key in ('accel','tau'):
            if key in parameters:
                vehicle.set(key,str(parameters[key]))
                assignments[key] += 1
        key = f'lcSpeedGain_{car.approach}_to_{car.exit_side}'
        if key in parameters:
            vehicle.set('lcSpeedGain',str(parameters[key]))
            assignments[key] += 1
    tree.write(run/name,encoding='utf-8',xml_declaration=True)
    dump(run.parent/'parameter_scope.json',{
        'scene_source':str(source),'seed':seed,'explicit_defaults':EXPLICIT_DEFAULTS,
        'calibrated_parameters':parameters,'parameter_vehicle_counts':dict(assignments),
        'removed_per_type_behavior_overrides':dict(removed),'runtime_local_speed_gain_mask':False,
        'preserved_min_gap_m_counts':dict(Counter(v.get('minGap') for v in types)),
        'source_file_sha256':{k:sha(source/k) for k in (*FIXED,name)},
        'route_sha256':sha(run/name),'profile_sha256':sha(profile),
    })
    simulate_worker(run,seed,profile)
    for name in FIXED:
        if sha(run/name)!=sha(source/name):
            raise ValueError(f'Fixed input changed: {name}')
    if signal_ref is None:
        return evaluate_run(run,run.parent/'evaluation')
    return evaluate_run(run,run.parent/'evaluation',signal_ref=Path(signal_ref))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--base',type=Path,default=BASE)
    parser.add_argument('--seed',type=int,required=True)
    args = parser.parse_args()
    rules,_ = load_protocol()
    if args.seed not in rules['seeds']:
        parser.error(f"Choose a registered evaluation seed from {rules['seeds']}")
    summary = run_seed(args.seed,args.output.resolve(),args.base.resolve())
    print(json.dumps(summary['verdict'],ensure_ascii=False))


if __name__=='__main__':
    main()
