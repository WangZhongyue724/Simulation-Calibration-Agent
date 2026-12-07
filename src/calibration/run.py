"""One controlled SUMO run + fixed evaluation + all figures. No search loop."""
from pathlib import Path
from datetime import datetime,timezone,timedelta
import argparse,csv,json,math,shutil,sys,traceback,xml.etree.ElementTree as ET
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[1]
sys.path.insert(0,str(HERE));sys.path.insert(0,str(HERE/'evaluation'));sys.path.insert(0,str(ROOT/'src/simulation'));sys.path.insert(0,str(ROOT/'src/reconstruction/demand'))
from evaluate import CONFIG,evaluate_run,load_protocol,sha,dump,RESULTS
import make_comparison as core
import initialize_observed as init


def settings(parameters=None,allow_unverified_speed_factor=False):
    model=json.loads((CONFIG/'base_model.json').read_text('utf-8'))
    values={k:v['value'] for k,v in model['parameters'].items()}
    for k,v in (parameters or {}).items():
        if k not in values:raise ValueError('Unknown parameter: '+k)
        spec=model['parameters'][k]
        if not isinstance(v,(int,float)) or isinstance(v,bool) or not math.isfinite(v):raise ValueError('Non-finite or nonnumeric value: '+k)
        if not spec['active'] and v!=spec['value']:
            if k!='speedFactor' or not allow_unverified_speed_factor:raise ValueError('Parameter is fixed/locked: '+k)
        if 'bounds' in spec and not spec['bounds'][0]<=v<=spec['bounds'][1]:raise ValueError('Out of pilot bounds: '+k)
        values[k]=float(v)
    return model,values


def prepare(out,scenario,model,values,seed):
    source=ROOT/'outputs/archive/south_only/sim' if scenario=='baseline' else ROOT/'outputs/archive/south_only/sim/signal_versions/after_signal_change'
    for name in ['diagnostic.net.xml','complete_cohort.csv','observed_trajectories.csv']:
        shutil.copy2(source/name,out/name)
    routes=ET.parse(source/'complete_cohort.rou.xml')
    for typ in routes.getroot().findall('vType'):
        typ.set('carFollowModel',model['car_follow_model']);typ.set('laneChangeModel',model['lane_change_model'])
        for k,v in values.items():typ.set(k,str(v))
    ET.indent(routes,space='  ');routes.write(out/'complete_cohort.rou.xml',encoding='utf-8',xml_declaration=True)
    config=ET.Element('configuration');inp=ET.SubElement(config,'input')
    ET.SubElement(inp,'net-file',value='diagnostic.net.xml');ET.SubElement(inp,'route-files',value='complete_cohort.rou.xml')
    time=ET.SubElement(config,'time');ET.SubElement(time,'begin',value='0');ET.SubElement(time,'end',value='900');ET.SubElement(time,'step-length',value='.1')
    ET.indent(config,space='  ');ET.ElementTree(config).write(out/'comparison.sumocfg',encoding='utf-8',xml_declaration=True)
    meta=json.loads((source/'manifest.json').read_text('utf-8'))
    for k in ['simulation_checks','video','artifacts_sha256','verification','generation_sources_sha256']:meta.pop(k,None)
    meta['calibration_model']=dict(model_id=model['model_id'],car_follow_model=model['car_follow_model'],
                                   lane_change_model=model['lane_change_model'],parameters=values,seed=seed,scenario=scenario,
                                   bounds_status=model['bounds_status'],source_directory=str(source))
    meta['run_status']='prepared'
    dump(out/'manifest.json',meta)


def append_history(out,result,scenario,values,seed,purpose):
    path=RESULTS/'iteration_history.csv';existing=[]
    if path.exists():
        with path.open(encoding='utf-8-sig',newline='') as f:existing=list(csv.DictReader(f))
    row=dict(iteration=len(existing)+1,run_id=out.name,scenario=scenario,seed=seed,
             purpose=purpose,
             valid=result.get('valid',False),protocol_sha256=sha(CONFIG/'protocol.json'),
             parameters=json.dumps(values,sort_keys=True),objective=result.get('objective'),
             **result.get('metrics',{}))
    # Fixed column order also accommodates runs that failed before extraction.
    cols=['iteration','run_id','scenario','seed','purpose','valid','protocol_sha256','parameters','objective',
          'entry_travel_time_mae_s','travel_time_bias_s','travel_time_w1_s','initial_remaining_time_mae_s',
          'movement_30s_count_mae_veh','cumulative_count_mae_veh','stopped_time_mae_s','stop_count_mae','mean_speed_mae_m_s']
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=cols);w.writeheader();w.writerows(existing);w.writerow(row)
    from plots import history_plot
    history_plot(path)
    links=''.join(f'<li><a href="runs/{r["run_id"]}/evaluation/report.html">运行 {r["iteration"]}：{r["run_id"]}</a> — 有效：{r["valid"]}</li>' for r in [*existing,row])
    (RESULTS/'iteration_results.html').write_text('<!doctype html><meta charset="utf-8"><title>标定迭代结果</title><h1>逐次运行与指标对比图</h1><p>尚未启动自动优化；不同信号场景分别记录。总分权重未审核。</p><ul>'+links+'</ul><img style="max-width:100%" src="iteration_metrics.png">',encoding='utf-8')


def evaluate(parameters=None,seed=42,scenario='rsm',run_name=None,allow_unverified_speed_factor=False,purpose='manual_evaluation'):
    if scenario not in ['baseline','rsm']:raise ValueError('Choose baseline or rsm')
    if not isinstance(seed,int) or isinstance(seed,bool) or not 0<=seed<2**31:raise ValueError('Seed must be a nonnegative integer <2**31')
    model,values=settings(parameters,allow_unverified_speed_factor)
    run_name=run_name or datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d_%H%M%S_%f')+f'_{scenario}_seed{seed}'
    if Path(run_name).name!=run_name or run_name in ['.','..']:raise ValueError('run_name must be a single directory name')
    out=RESULTS/'runs'/run_name;out.mkdir(parents=True,exist_ok=False)
    dump(out/'parameters_used.json',dict(model_id=model['model_id'],parameters=values,seed=seed,scenario=scenario))
    simulation_error=None
    try:
        prepare(out,scenario,model,values,seed)
        meta=json.loads((out/'manifest.json').read_text('utf-8'));meta['calibration_model']['purpose']=purpose;dump(out/'manifest.json',meta)
        core.HERE=out;init.HERE=out
        init.simulate_aligned(signal_mode='baseline' if scenario=='baseline' else 'absolute_timeline',
                              seed=seed,simulation_end_s=load_protocol()['horizon_s']+1,require_complete=False)
    except Exception:
        simulation_error=traceback.format_exc()
        (out/'simulation_error.txt').write_text(simulation_error,encoding='utf-8')
    f=out/'manifest.json'
    if f.exists():
        meta=json.loads(f.read_text('utf-8'));meta['run_status']='failed' if simulation_error else 'simulation_finished';dump(f,meta)
    try:
        result=evaluate_run(out)
    except Exception:
        error=traceback.format_exc();folder=out/'evaluation';folder.mkdir(exist_ok=True)
        result=dict(valid=False,metrics={},objective=None,diagnostics=[dict(issues=['Evaluation unavailable; inspect error logs'])],run_directory=str(out))
        dump(folder/'metrics.json',result)
        (folder/'evaluation_error.txt').write_text(error,encoding='utf-8')
        (folder/'report.html').write_text('<!doctype html><meta charset="utf-8"><h1>运行无法评价</h1><p>没有足够有效轨迹，未制造对比图或填零误差。请查看本目录与上级目录错误日志。</p>',encoding='utf-8')
    append_history(out,result,scenario,values,seed,purpose)
    return dict(**result,report=str(out/'evaluation/report.html'),output_directory=str(out))


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--parameters',default=str(CONFIG/'parameters.json'))
    ap.add_argument('--seed',type=int,default=42);ap.add_argument('--scenario',choices=['baseline','rsm'],default='rsm')
    ap.add_argument('--run-name');ap.add_argument('--allow-unverified-speed-factor',action='store_true');a=ap.parse_args()
    r=evaluate(json.loads(Path(a.parameters).read_text('utf-8')),a.seed,a.scenario,a.run_name,a.allow_unverified_speed_factor)
    print(json.dumps(dict(valid=r['valid'],metrics=r['metrics'],objective=r['objective'],report=r['report']),ensure_ascii=False,indent=2))
    if not r['valid']:sys.exit(2)
