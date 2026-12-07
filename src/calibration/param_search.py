"""Replay the approved J2 development baseline before running endpoint sensitivities."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import shutil
from statistics import mean
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

if not __package__:
    sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from src.calibration.evaluation.evaluator import PROTOCOL, evaluate_run, load_protocol
from src.calibration.evaluation import extractors as ex
from src.calibration.evaluation.verifier import verify
from src.calibration.j2_evaluator import ROOT, SCENE_FILES, dump, sha
from src.calibration.j2_search import propose

TEMPLATE = ROOT/'configs/calibration/j2_parameter_search.json'
ROUTES = 'complete_cohort.rou.xml'
SCORE_STAGE = '5_behavior_calibration'
SAFETY_STAGE = '4_safety_and_alignment'
TRACK_CASES = ('S1-1425','S1-456','S1-538')
RESULT_KEYS = ('verdict','objective','stages','anomaly_events','context_events')


def read_json(path):
    return json.loads(Path(path).read_text('utf-8'))


def configure(protocol_path,template_path):
    rules,digest = load_protocol(protocol_path)
    config = read_json(template_path)
    specs = rules['search']['parameters']
    active = tuple(config['active_parameters'])
    if not active or len(active)!=len(set(active)) or not set(active)<=set(specs):
        raise ValueError('Invalid active parameter list')
    defaults = {k:item['default'] for k,item in specs.items()}
    narrowed = config.get('bounds',{k:specs[k]['bounds'] for k in active})
    if set(narrowed)!=set(active):
        raise ValueError('Search bounds must match the active parameter list')
    bounds = {k:tuple(narrowed[k]) for k in active}
    if any(not np.isfinite([lo,hi]).all() or lo>=hi or not lo<=defaults[k]<=hi or
           lo<specs[k]['bounds'][0] or hi>specs[k]['bounds'][1]
           for k,(lo,hi) in bounds.items()):
        raise ValueError('Invalid frozen parameter bounds')
    baseline = config['development_baseline']
    seeds = tuple(config['sweep_seeds'])
    if (baseline['status']!='approved_for_development' or baseline['independent_holdout']!='reserved'
            or baseline['protocol_sha256']!=digest or seeds!=tuple(rules['seeds'])):
        raise ValueError('Expected the approved same-protocol development baseline and frozen seeds')
    if config['sweep_fractions']!=[0,1] or not isinstance(config['bo_steps'],int) or config['bo_steps']<0:
        raise ValueError('Invalid configured budget')
    references = {}
    for seed in seeds:
        directory = ROOT/baseline['root']/f'seed{seed}'
        summary_path = directory/'evaluation/eval_summary.json'
        reference = (directory/'sim').resolve()
        summary = read_json(summary_path)
        if (sha(summary_path)!=baseline['summary_sha256_by_seed'][str(seed)] or
                summary['meta']['protocol_sha256']!=digest or summary['meta']['seed']!=seed or
                Path(summary['meta']['run']).resolve()!=reference or
                not summary['verdict']['objective_valid']):
            raise ValueError(f'Development baseline identity mismatch, seed {seed}')
        arrival = config['simulation']['arrival_lane_map']
        if (sha(reference/'diagnostic.net.xml')!=baseline['network_sha256'] or
                sha(reference/arrival)!=baseline['arrival_lane_sha256_by_seed'][str(seed)] or
                any(sha(reference/name)!=value for name,value in summary['meta']['input_sha256'].items())):
            raise ValueError(f'Development baseline inputs changed, seed {seed}')
        references[seed] = (reference,summary_path,summary)
    return rules,digest,config,defaults,bounds,references


def create_trials(defaults,bounds):
    for key,(lo,hi) in bounds.items():
        for name,value in [('low',lo),('high',hi)]:
            if value!=defaults[key]:
                yield f'{key}_{name}',{**defaults,key:value}


def patch_routes(source,target,parameters,defaults,passenger_ids):
    changes = {key:value for key,value in parameters.items() if value!=defaults[key]}
    if not changes:
        shutil.copyfile(source,target)
        return
    tree = ET.parse(source)
    selected = set()
    for node in tree.getroot().findall('vType'):
        ident = node.get('id').removeprefix('type_')
        if ident in passenger_ids:
            for key,value in changes.items():
                if float(node.get(key))!=defaults[key]:
                    raise ValueError(f'Unexpected reference value for {ident} {key}')
                node.set(key,str(value))
            selected.add(ident)
    if selected!=passenger_ids:
        raise ValueError('Passenger route types do not match the fixed cohort')
    tree.write(target,encoding='utf-8',xml_declaration=True)


def simulate_worker(run, seed, profile_path):
    profile = read_json(profile_path)
    arrivals = read_json(run/profile.pop('arrival_lane_map'))
    sys.path.insert(0,str(ROOT/'src/reconstruction/demand'))
    from initialize_observed import simulate_aligned
    simulate_aligned(seed=seed,directory=run,arrival_lanes=arrivals,**profile)


def verify_requests(reference,run):
    baseline,candidate = (pd.read_csv(p/'input_states.csv',dtype=str,keep_default_na=False)
                          .set_index('trajectory').sort_index() for p in (reference,run))
    responsive = ['placement','requested_lane_position_m']
    if not baseline.drop(columns=responsive).equals(candidate.drop(columns=responsive)):
        raise ValueError('Fixed observed entry requests changed')
    changed = (baseline[responsive]!=candidate[responsive]).any(axis=1)
    return candidate.index[changed].tolist()


def run_candidate(reference,root,parameters,defaults,seed,protocol_path,profile):
    run = root/'simulation'
    run.mkdir(parents=True,exist_ok=False)
    log = root/'runner.log'
    entry = dict(parameters=parameters,seed=seed,run=str(root),logs=str(log))
    try:
        fixed = (*SCENE_FILES,'post_entry_observed_trajectories.csv',profile['arrival_lane_map'])
        hashes = {name:sha(reference/name) for name in (*fixed,ROUTES,'manifest.json','input_states.csv')}
        for name in fixed:
            shutil.copyfile(reference/name,run/name)
        cohort = pd.read_csv(reference/'complete_cohort.csv')
        passenger = set(cohort.loc[cohort.sumo_vclass.eq('passenger'),'trajectory'])
        patch_routes(reference/ROUTES,run/ROUTES,parameters,defaults,passenger)
        meta = read_json(reference/'manifest.json')
        for key in ('simulation_checks','video','artifacts_sha256'):
            meta.pop(key,None)
        dump(run/'manifest.json',meta)
        profile_path = root/'simulation_profile.json'
        dump(profile_path,profile)
        with log.open('w',encoding='utf-8') as stream:
            subprocess.run([sys.executable,'-B',str(Path(__file__).resolve()),'--simulate-candidate',
                            str(run),'--seed',str(seed),'--profile',str(profile_path)],
                           stdout=stream,stderr=subprocess.STDOUT,check=True)
        if any(sha(reference/name)!=value for name,value in hashes.items()):
            raise ValueError('Development reference changed during the candidate run')
        if any(sha(run/name)!=hashes[name] for name in fixed):
            raise ValueError('Candidate altered a fixed input')
        signal_a,signal_b = (pd.read_csv(p/'actual_signal_states.csv').set_index('time_s').state
                             for p in (reference,run))
        common = signal_a.index.intersection(signal_b.index)
        if not len(common) or not signal_a.loc[common].equals(signal_b.loc[common]):
            raise ValueError('Actual signal changed on the common clock')
        entry['adaptive_insertion_vehicles'] = verify_requests(reference,run)
        summary = evaluate_run(run,root/'evaluation',protocol_path)
        if summary['meta']['seed']!=seed:
            raise ValueError('The requested simulation seed was not used')
        entry.update(summary=str(root/'evaluation/eval_summary.json'),
                     objective_valid=summary['verdict']['objective_valid'],
                     total_score=summary['verdict']['total_score'])
    except (OSError,ValueError,KeyError,RuntimeError,subprocess.CalledProcessError) as error:
        entry.update(objective_valid=False,total_score=None,error=str(error))
    dump(root/'run_result.json',entry)
    return entry


def exact_replay(entry,approved):
    if not entry['objective_valid']:
        return ['replay_invalid']
    candidate = read_json(entry['summary'])
    def comparable(summary):
        stages = summary['stages']
        adjusted = {}
        for name, stage in stages.items():
            approved_stage = approved['stages'].get(name, {})
            if 'extended_metrics' in stage and 'extended_metrics' not in approved_stage:
                stage = {key: value for key, value in stage.items() if key != 'extended_metrics'}
            adjusted[name] = stage
        return adjusted

    changed = [key for key in RESULT_KEYS if key!='stages' and candidate[key]!=approved[key]]
    if comparable(candidate)!=comparable(approved):
        changed.append('stages')
    if candidate['meta']['artifacts']!=approved['meta']['artifacts']:
        changed.append('artifact_content')
    if candidate['meta']['observation_sha256']!=approved['meta']['observation_sha256']:
        changed.append('observation')
    return changed


def responses(entry,reference_summary,trial,rules):
    summary = read_json(entry['summary'])
    eval_dir = Path(entry['summary']).parent
    run = Path(entry['run'])/'simulation'
    pairs = pd.read_csv(eval_dir/'vehicle_pairs.csv').set_index('trajectory')
    cycles = pd.read_csv(eval_dir/'cycle_metrics.csv',dtype={'lane':str})
    observed_group = cycles[cycles.movement.eq('N_to_E')]
    starts = observed_group[observed_group.lane.eq('all')].start_s.to_numpy()
    cycle_rows = observed_group[observed_group.lane.isin(['11','12'])].assign(trial=trial,seed=entry['seed'])
    behavior = summary['stages'][SCORE_STAGE]
    groups = behavior['groups']
    score = summary['verdict']['total_score']
    reference_score = reference_summary['verdict']['total_score']
    stage = summary['stages'][SAFETY_STAGE]
    diag = dict(trial=trial,seed=entry['seed'],**entry['parameters'],score=score,
                score_delta=score-reference_score if score is not None else None,
                hard_gates_passed=summary['verdict']['hard_gates_passed'],
                completed=stage['completed'],collisions=stage['collisions'],teleports=stage['teleports'],
                **behavior['objectives'],exit_mae_s=behavior['exit_mae_s'],
                north_left_exit_mae_s=groups['N_to_E']['exit_error']['mae'],
                north_through_exit_mae_s=groups['N_to_S']['exit_error']['mae'],
                west_to_north_exit_mae_s=groups['W_to_N']['exit_error']['mae'])
    for movement in ('N_to_E','N_to_S','W_to_N'):
        value = groups[movement]['exit_error']['mae']
        baseline = reference_summary['stages'][SCORE_STAGE]['groups'][movement]['exit_error']['mae']
        diag[f'{movement}_mae_delta_s'] = value-baseline if value is not None and baseline is not None else None
    observed = ex.read_observed(run/'post_entry_observed_trajectories.csv',rules['observation']['origin_unix_ms'])
    sim = ex.read_simulation(run/'simulation.fcd.xml',rules['step_s'],None)
    lane_codes = {**rules['queue']['simulated_lane_codes'],**rules['discharge_internal_lanes']}
    sim['lane'] = sim.lane.map(lane_codes)
    tracks = {name:ex.trajectory_groups(frame[frame.trajectory.isin(TRACK_CASES)])
              for name,frame in [('observed',observed),('simulated',sim)]}
    key_rows = []
    for ident in TRACK_CASES:
        row = dict(trial=trial,seed=entry['seed'],trajectory=ident,exit_error_s=pairs.loc[ident,'exit_error_s'])
        for source,group in tracks.items():
            event = ex.cross(group.get(ident),rules['north_discharge_section'])
            row[f'{source}_stop_s'] = event[0] if event else None
            row[f'{source}_cycle'] = int(np.searchsorted(starts,event[0],side='right')) if event else None
            row[f'{source}_lane'] = event[2] if event else None
        key_rows.append(row)
    return diag,cycle_rows,key_rows


def run_batch(tasks, workers):
    with ThreadPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(lambda args:run_candidate(*args),tasks))


def reproduce(out, protocol_path, config, defaults, references, workers, plan):
    tasks = [(ref,out/f'seed{seed}',defaults,defaults,seed,protocol_path,config['simulation'])
             for seed,(ref,_,_) in references.items()]
    entries = run_batch(tasks,workers)
    return reproduction_checks(out,plan,references,entries)


def reproduction_checks(out,plan,references,entries):
    checks = []
    for entry in entries:
        approved = references[entry['seed']][2]
        changed = exact_replay(entry,approved)
        checks.append(dict(seed=entry['seed'],differences=changed,source_score=approved['verdict']['total_score'],
                           replay_score=entry['total_score'],summary=entry.get('summary'),run=entry['run']))
    result = dict(plan,passed=all(not row['differences'] for row in checks),per_seed=checks)
    dump(out/'reproduction_checks.json',result)
    return result


def validate_reproduction(reproduction,plan,references):
    data = read_json(reproduction/'reproduction_checks.json')
    if (not data['passed'] or any(data.get(k)!=plan[k] for k in
                                 ('baseline_id','protocol_sha256','search_config_sha256')) or
            [row['seed'] for row in data['per_seed']]!=list(references)):
        raise ValueError('A complete zero-difference reproduction is required before the sweep')
    evaluations = {}
    for row in data['per_seed']:
        root = Path(row['run'])
        result = read_json(root/'run_result.json')
        if result['seed']!=row['seed'] or exact_replay(result,references[row['seed']][2]):
            raise ValueError(f"Reproduction data mismatch at seed {row['seed']}")
        evaluations[row['seed']] = result
    return evaluations


def sweep(out, protocol_path, config, rules, defaults, bounds, references, workers, replay):
    points = list(create_trials(defaults,bounds))
    tasks = [(references[seed][0],out/trial/f'seed{seed}',parameters,defaults,seed,protocol_path,config['simulation'])
             for trial,parameters in points for seed in references]
    entries = run_batch(tasks,workers)
    table,cycles,vehicles,decisions = [],[],[],[]
    for trial,records in [('baseline',list(replay.values())),*((trial,[entry for entry in entries
                          if Path(entry['run']).parent.name==trial]) for trial,_ in points)]:
        for entry in records:
            if 'summary' in entry:
                values,cycle_rows,veh_rows = responses(entry,references[entry['seed']][2],trial,rules)
                table.append(values)
                cycles.append(cycle_rows)
                vehicles.extend(veh_rows)
            else:
                table.append(dict(trial=trial,seed=entry['seed'],**entry['parameters'],
                                  score=None,hard_gates_passed=False,error=entry['error']))
        if trial!='baseline':
            evaluated = [read_json(r['summary']) for r in records if 'summary' in r]
            if len(evaluated)==len(references):
                decisions.append(dict(trial=trial,**verify([v[2] for v in references.values()],evaluated)))
            else:
                decisions.append(dict(trial=trial,decision='reject',reasons=['Missing candidate evaluation']))
    pd.DataFrame(table).to_csv(out/'sensitivity_summary.csv',index=False,float_format='%.9f')
    pd.concat(cycles,ignore_index=True).to_csv(out/'cycle_response.csv',index=False,float_format='%.9f')
    pd.DataFrame(vehicles).to_csv(out/'key_vehicle_response.csv',index=False,float_format='%.9f')
    dump(out/'paired_sensitivity_verdicts.json',decisions)
    return dict(actual_simulations=len(entries),trials=len(points),valid=sum(r['objective_valid'] for r in entries))


def load_warm_start(config, references, defaults, bounds):
    root = (ROOT/config['warm_start_root']).resolve()
    replay = read_json(root/'reproduction/reproduction_checks.json')
    expected = config['development_baseline']
    if (not replay['passed'] or replay['baseline_id']!=expected['id'] or
            replay['protocol_sha256']!=expected['protocol_sha256'] or
            replay['seeds']!=list(references)):
        raise ValueError('Prior reproduction does not match the approved development scene')
    history = []
    for trial in config['warm_start_points']:
        directory = root/'reproduction' if trial=='baseline' else root/'sweep'/trial
        runs = []
        for seed,(reference,_,approved) in references.items():
            dest = directory/f'seed{seed}'
            entry = read_json(dest/'run_result.json')
            if (Path(entry['run']).resolve()!=dest or entry['seed']!=seed or
                    not entry['objective_valid'] or read_json(dest/'simulation_profile.json')!=config['simulation']):
                raise ValueError(f'Warm-start run identity or profile mismatch: {trial} seed {seed}')
            if trial=='baseline' and exact_replay(entry,approved):
                raise ValueError(f'Warm-start baseline reproduction differs at seed {seed}')
            current = read_json(dest/'evaluation/eval_summary.json')
            identity = current['meta']
            if (Path(entry['summary']).resolve()!=dest/'evaluation/eval_summary.json' or
                    Path(identity['run']).resolve()!=dest/'simulation' or
                    identity['seed']!=seed or identity['protocol_sha256']!=expected['protocol_sha256'] or
                    identity['observation_sha256']!=approved['meta']['observation_sha256'] or
                    current['verdict']['total_score']!=entry['total_score'] or
                    identity['input_sha256']['diagnostic.net.xml']!=expected['network_sha256']):
                raise ValueError(f'Warm-start evaluation drift: {trial} seed {seed}')
            stored = dest/'simulation'/config['simulation']['arrival_lane_map']
            if sha(stored)!=sha(reference/config['simulation']['arrival_lane_map']):
                raise ValueError(f'Warm-start arrival lane mapping changed: {trial} seed {seed}')
            runs.append(entry)
        parameters = runs[0]['parameters']
        if (set(parameters)!=set(defaults) or any(r['parameters']!=parameters for r in runs) or
                any(not lo<=parameters[key]<=hi for key,(lo,hi) in bounds.items()) or
                any(parameters[key]!=defaults[key] for key in defaults if key not in bounds)):
            raise ValueError(f'Warm-start point outside the approved search space: {trial}')
        history.append((trial,parameters,runs))
    return history


def score_trial(trial, parameters, runs, references, source, iteration):
    baseline = [row[2] for row in references.values()]
    seed_rows,evaluated = [],[]
    for run in runs:
        summary = read_json(run['summary']) if 'summary' in run else None
        if summary is not None:
            evaluated.append(summary)
        stages = summary['stages'] if summary else {}
        behavior = stages.get(SCORE_STAGE,{})
        safety = stages.get(SAFETY_STAGE,{})
        seed_rows.append(dict(seed=run['seed'],run=run['run'],summary=run.get('summary'),log=run['logs'],
                              total_score=run['total_score'],objective_valid=run['objective_valid'],
                              completed=safety.get('completed'),collisions=safety.get('collisions'),
                              teleports=safety.get('teleports'),metrics=behavior.get('objectives'),
                              north_left_exit_mae_s=behavior.get('groups',{}).get('N_to_E',{}).get('exit_error',{}).get('mae'),
                              error=run.get('error'),blocking_reasons=summary['verdict']['blocking_reasons']
                              if summary else None))
    valid = len(runs)==len(references) and all(r['objective_valid'] for r in runs)
    decision = verify(baseline,evaluated) if len(evaluated)==len(references) else {
        'decision':'reject','reasons':['Missing candidate evaluation']}
    return dict(trial=trial,source=source,iteration=iteration,parameters=parameters,
                objective=mean(r['total_score'] for r in runs) if valid else None,
                gate_passed=valid,eligible=valid and not decision['reasons'],
                pairing=decision,seed_results=seed_rows)


def bayesian_optimize(out, protocol_path, config, rules, defaults, bounds, references, workers, warm):
    active = tuple(bounds)
    spans = np.array(list(bounds.values()),dtype=float)
    rng = np.random.default_rng(config['proposal_seed'])
    pool = np.r_[rng.uniform(size=(config['candidate_pool_size'],2)),
                 np.array([(x,y) for x in np.linspace(0,1,17) for y in np.linspace(0,1,17)])]
    history = []
    ledger = out/'iteration_ledger.jsonl'

    def record(row):
        history.append(row)
        with ledger.open('a',encoding='utf-8') as stream:
            stream.write(json.dumps(row,ensure_ascii=False,allow_nan=False)+'\n')
    for trial,parameters,runs in warm:
        record(score_trial(trial,parameters,runs,references,'historical_warm_start',0))

    for iteration in range(1,config['bo_steps']+1):
        training = [row for row in history if row['objective'] is not None]
        if len(training)<config['minimum_valid_training_runs']:
            raise ValueError('Insufficient complete valid GP training points')
        parameters = {**defaults,**propose(training,history,spans,pool,active)}
        label = f'bo_{iteration:02d}'
        tasks = [(ref,out/label/f'seed{seed}',parameters,defaults,seed,protocol_path,config['simulation'])
                 for seed,(ref,_,_) in references.items()]
        runs = run_batch(tasks,workers)
        record(score_trial(label,parameters,runs,references,'gp_ei',iteration))

    eligible = [row for row in history if row['eligible']]
    winner = min(eligible,key=lambda row:row['objective']) if eligible else None
    new_valid = [row for row in history if row['source']=='gp_ei' and row['gate_passed']]
    best_new = min(new_valid,key=lambda row:row['objective']) if new_valid else None
    dump(out/'best_candidate.json',dict(locked=winner is not None,development_candidate=winner,
                                       lowest_scoring_new_proposal=best_new,
                                       independent_holdout_used=False))
    if winner:
        lock = dict(trial=winner['trial'],parameters=winner['parameters'],training_seed_group=list(references),
                    protocol_sha256=config['development_baseline']['protocol_sha256'],
                    network_sha256=config['development_baseline']['network_sha256'],
                    seed_summaries={str(row['seed']):dict(path=row['summary'],sha256=sha(row['summary']))
                                    for row in winner['seed_results']})
        dump(out/'candidate_lock.json',lock)
        dump(out/'paired_verdict.json',winner['pairing'])
    scores = []
    for row in history:
        for item in row['seed_results']:
            scores.append(dict(trial=row['trial'],source=row['source'],iteration=row['iteration'],
                               **row['parameters'],seed=item['seed'],score=item['total_score'],
                               feasible_all_seeds=row['gate_passed'],eligible=row['eligible'],
                               completed=item['completed'],collisions=item['collisions'],teleports=item['teleports'],
                               north_left_exit_mae_s=item['north_left_exit_mae_s'],**(item['metrics'] or {})))
    pd.DataFrame(scores).to_csv(out/'bo_scores.csv',index=False,float_format='%.9f')
    if winner:
        phases,vehicles = [],[]
        for item in winner['seed_results']:
            entry = {**item,'parameters':winner['parameters']}
            _,cycle_rows,key_rows = responses(entry,references[item['seed']][2],winner['trial'],rules)
            phases.append(cycle_rows)
            vehicles.extend(key_rows)
        pd.concat(phases,ignore_index=True).to_csv(out/'winner_cycle_response.csv',index=False,float_format='%.9f')
        pd.DataFrame(vehicles).to_csv(out/'winner_key_vehicle_response.csv',index=False,float_format='%.9f')
    return dict(bo_iterations=config['bo_steps'],actual_simulations=config['bo_steps']*len(references),
                all_new_candidates_passed=all(row['gate_passed'] for row in history if row['source']=='gp_ei'),
                locked_candidate=winner['trial'] if winner else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--dry-run',action='store_true')
    action.add_argument('--reproduce',action='store_true')
    action.add_argument('--sweep',action='store_true')
    action.add_argument('--bo',action='store_true')
    action.add_argument('--simulate-candidate',type=Path,help=argparse.SUPPRESS)
    parser.add_argument('--seed',type=int,help=argparse.SUPPRESS)
    parser.add_argument('--profile',type=Path,help=argparse.SUPPRESS)
    parser.add_argument('--reproduction',type=Path)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--protocol',type=Path,default=PROTOCOL)
    parser.add_argument('--template',type=Path,default=TEMPLATE)
    parser.add_argument('--workers',type=int,default=3)
    args = parser.parse_args()
    if args.simulate_candidate:
        if args.seed is None or args.profile is None:
            parser.error('Internal execution requires a seed and a simulation profile')
        simulate_worker(args.simulate_candidate,args.seed,args.profile)
        return
    if not args.output or args.workers<1 or (args.sweep and not args.reproduction):
        parser.error('An output directory, positive worker count, and prior reproduction for a sweep are required')
    out = args.output.resolve()
    rules,digest,config,defaults,bounds,references = configure(args.protocol.resolve(),args.template.resolve())
    if not out.is_relative_to(ROOT/'outputs/evaluation_validation') or out.exists() or any(
            out.is_relative_to(ref.parent) for ref,_,_ in references.values()):
        parser.error('Use an isolated new evaluation directory')
    phase = 'reproduce' if args.reproduce else 'sweep' if args.sweep else 'bo' if args.bo else 'dry-run'
    plan = dict(mode=phase,baseline_id=config['development_baseline']['id'],protocol_sha256=digest,
                search_config_sha256=sha(args.template),network_sha256=config['development_baseline']['network_sha256'],
                seeds=list(references),endpoint_trials=dict(create_trials(defaults,bounds)),render_in_loop=False,
                bo_started=args.bo,bo_steps=config['bo_steps'],bounds=bounds,independent_holdout_used=False)
    if args.sweep:
        replay = validate_reproduction(args.reproduction.resolve(),plan,references)
    if args.bo:
        if tuple(bounds)!=('accel','tau') or config['bo_steps']<1:
            parser.error('BO requires the two approved active parameters and positive budget')
        warm = load_warm_start(config,references,defaults,bounds)
    out.mkdir(parents=True,exist_ok=False)
    dump(out/'search_plan.json',plan)
    if args.reproduce:
        result = reproduce(out,args.protocol.resolve(),config,defaults,references,args.workers,plan)
    elif args.sweep:
        result = sweep(out,args.protocol.resolve(),config,rules,defaults,bounds,references,args.workers,replay)
        dump(out/'sweep_result.json',result)
    elif args.bo:
        result = bayesian_optimize(out,args.protocol.resolve(),config,rules,defaults,bounds,references,args.workers,warm)
        dump(out/'bo_result.json',result)
    else:
        result = dict(plan,actual_simulations=0)
    print(json.dumps(result,indent=2,ensure_ascii=False))
    if args.reproduce and not result['passed']:
        sys.exit(2)


if __name__=='__main__':
    main()
