"""Deterministic, same-definition observation/FCD evaluator for the fixed J2 cohort.

No optimization, no deleting missing vehicles, no treating supplied arrivals as fit.
"""
from pathlib import Path
import argparse,csv,hashlib,json,math,re,sys,traceback
import xml.etree.ElementTree as ET
import numpy as np
import pandas as pd

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
CONFIG=ROOT/'configs/calibration'
RESULTS=ROOT/'outputs/experiments/model_validation/eval'


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def load_protocol():return json.loads((CONFIG/'protocol.json').read_text('utf-8'))


def dump(path,value):
    Path(path).write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')


def crossing(track,gate,start=0,max_gap=.100001):
    """First directed crossing with continuous adjacent samples and lateral bounds."""
    t=track.t.to_numpy(float);axis=gate['axis']
    a=track[axis].to_numpy(float);lat=track['y' if axis=='x' else 'x'].to_numpy(float)
    sign=gate['sign'];value=gate['value'];dt=np.diff(t)
    inds=np.where((sign*(a[:-1]-value)<0)&(sign*(a[1:]-value)>=0)&(dt>0)&(dt<=max_gap))[0]
    for i in inds:
        alpha=(value-a[i])/(a[i+1]-a[i]);tm=t[i]+alpha*dt[i]
        lateral=lat[i]+alpha*(lat[i+1]-lat[i])
        if tm>=start and gate['lateral_min']<=lateral<=gate['lateral_max']:
            return float(tm)
    return None


def interval_stats(t,v,start,end,threshold=.5,min_duration=1.):
    """Linear interpolation at interval/threshold boundaries; duration-based stops."""
    t=np.asarray(t,float);v=np.asarray(v,float)
    if len(t)<2 or start<t[0]-1e-7 or end>t[-1]+1e-7 or end<=start:
        raise ValueError('Interval is not bracketed by samples')
    middle=(t>start)&(t<end)
    tt=np.r_[start,t[middle],end];vv=np.interp(tt,t,v)
    low=[]
    for a,b,va,vb in zip(tt[:-1],tt[1:],vv[:-1],vv[1:]):
        if va<threshold and vb<threshold:low.append((a,b))
        elif (va<threshold)!=(vb<threshold):
            x=a+(threshold-va)/(vb-va)*(b-a)
            low.append((a,x) if va<threshold else (x,b))
    merged=[]
    for a,b in low:
        if b-a<1e-10:continue
        if merged and abs(merged[-1][1]-a)<1e-8:merged[-1]=(merged[-1][0],b)
        else:merged.append((a,b))
    episodes=[(a,b) for a,b in merged if b-a>=min_duration-1e-8]
    mean=float(np.trapezoid(vv,tt)/(end-start))
    return dict(stopped_time_s=float(sum(b-a for a,b in episodes)),stop_count=len(episodes),mean_speed_m_s=mean)


def network_signature(path):
    def sig(e):return(e.tag,tuple(sorted(e.attrib.items())),tuple(sig(c) for c in e))
    root=ET.parse(path).getroot()
    return hashlib.sha256(repr([sig(e) for e in root if e.tag!='tlLogic']).encode()).hexdigest()


def fixed_route_signature(path):
    root=ET.parse(path).getroot()
    types={e.get('id'):{k:e.get(k) for k in ['length','width','vClass','maxSpeed']} for e in root.findall('vType')}
    routes={e.get('id'):e.get('edges') for e in root.findall('route')}
    return types,routes


def source_hashes(p):
    return {k:sha(ROOT/p[k]) for k in ['cohort','input_plan','raw_trajectories','coordinate_transform']}


def observations(p):
    inputs=source_hashes(p)
    key=hashlib.sha256(json.dumps(dict(protocol=p,sources=inputs),sort_keys=True).encode()).hexdigest()
    cache=RESULTS/'observed_reference'
    manifest=cache/'reference_manifest.json'
    if manifest.exists() and json.loads(manifest.read_text('utf-8')).get('key')==key:
        return pd.read_csv(cache/'samples.csv'),inputs,key
    cols=['vehicle_id','frame_id','global_time','global_x','global_y','v_vel']
    cohort=pd.read_csv(ROOT/p['cohort'])
    d=pd.read_csv(ROOT/p['raw_trajectories'],usecols=cols)
    d=d[(d.global_time-100*d.frame_id==p['trajectory_segment_key'])&d.vehicle_id.isin(cohort.vehicle_id)].copy()
    tf=json.loads((ROOT/p['coordinate_transform']).read_text('utf-8'))
    xy=(d[['global_x','global_y']].to_numpy()-tf['global_origin_ft'])@np.array(tf['matrix'])+tf['sumo_offset_m']
    d['x']=xy[:,0];d['y']=xy[:,1]
    d['t']=(d.global_time-p['time_origin_unix_ms'])/1000
    d['speed']=d.v_vel*.3048
    d['trajectory']='S1-'+d.vehicle_id.astype(str)
    d=d[(d.t>=0)&(d.t<=p['horizon_s']+.2)][['trajectory','t','x','y','speed']].sort_values(['trajectory','t'])
    cache.mkdir(parents=True,exist_ok=True)
    d.to_csv(cache/'samples.csv',index=False,float_format='%.10f',encoding='utf-8-sig')
    dump(manifest,dict(key=key,sources=inputs,protocol=p,reason='Full raw trajectories retain exit bracketing points omitted by clipped video samples.'))
    return d,inputs,key


def read_fcd(path):
    rows=[];last=-1
    for _,node in ET.iterparse(path,events=['end']):
        if node.tag=='timestep':
            t=float(node.get('time'))
            if t<=last:raise ValueError('FCD timestep not strictly increasing')
            last=t
            for v in node.findall('vehicle'):
                rows.append((v.get('id'),t,float(v.get('x')),float(v.get('y')),float(v.get('speed'))))
            node.clear()
    return pd.DataFrame(rows,columns=['trajectory','t','x','y','speed']),last


def extract(samples,cohort,plan,p):
    rows=[];errors=[];groups={k:g.sort_values('t') for k,g in samples.groupby('trajectory')}
    for v in cohort.itertuples():
        state=plan.loc[v.trajectory];start=float(state.input_time_s)
        row=dict(trajectory=v.trajectory,kind=state.kind,exit_side=v.exit_side,movement=v.movement,start_s=start,
                 exit_s=None,travel_time_s=None,stopped_time_s=None,stop_count=None,mean_speed_m_s=None,status='missing')
        g=groups.get(v.trajectory)
        problem=[]
        if g is None:problem.append('missing_vehicle')
        else:
            exact=g[np.isclose(g.t,start,rtol=0,atol=1e-7)]
            if len(exact)!=1:problem.append('missing_or_duplicate_input_sample')
            else:
                q=exact.iloc[0]
                if math.hypot(q.x-state.x,q.y-state.y)>1e-5:problem.append('input_position_mismatch')
                if abs(q.speed-state.speed_m_s)>1e-5:problem.append('input_speed_mismatch')
            exits=[(tm,side) for side,gate in p['exit_gates'].items()
                   if (tm:=crossing(g,gate,start,p['max_adjacent_gap_s'])) is not None and tm<p['horizon_s']]
            if not exits:problem.append('no_exit_before_horizon')
            else:
                end,side=min(exits)
                if side!=v.exit_side:problem.append('wrong_first_exit')
                relevant=g[(g.t>=start-1e-8)&(g.t<=end+p['max_adjacent_gap_s'])]
                if np.any(np.diff(relevant.t)<=0) or np.any(np.diff(relevant.t)>p['max_adjacent_gap_s']):problem.append('discontinuous_track')
                row.update(exit_s=end,travel_time_s=end-start)
                if not problem:
                    try:row.update(interval_stats(g.t,g.speed,start,end,p['stop_speed_m_s'],p['stop_min_duration_s']))
                    except ValueError as e:problem.append(str(e))
        row['status']='ok' if not problem else '|'.join(problem)
        if problem:errors.append(dict(trajectory=v.trajectory,issues=problem))
        rows.append(row)
    unexpected=sorted(set(groups)-set(cohort.trajectory))
    if unexpected:errors.append(dict(trajectory='UNEXPECTED',issues=unexpected))
    return pd.DataFrame(rows),errors


def error_stats(a,b):
    a=np.asarray(a,float);b=np.asarray(b,float)
    if len(a)==0:return dict(n=0,mae=None,bias=None,rmse=None,w1=None)
    e=b-a
    return dict(n=len(a),mae=float(np.mean(abs(e))),bias=float(np.mean(e)),
                rmse=float(np.sqrt(np.mean(e*e))),w1=float(np.mean(abs(np.sort(b)-np.sort(a)))))


def grouped_metrics(pair):
    out=[]
    for kind in ['all','entry','initial']:
        for side in ['all','N','W','E']:
            g=pair
            if kind!='all':g=g[g.kind==kind]
            if side!='all':g=g[g.exit_side==side]
            ok=g[(g.status_obs=='ok')&(g.status_sim=='ok')]
            for col in ['travel_time_s','stopped_time_s','stop_count','mean_speed_m_s']:
                stats=error_stats(ok[col+'_obs'],ok[col+'_sim'])
                out.append(dict(kind=kind,exit_side=side,metric=col,expected_n=len(g),complete=len(ok)==len(g),**stats))
    return pd.DataFrame(out)


def count_tables(obs,sim,p):
    rows=[];curves=[]
    bins=np.arange(0,p['horizon_s']+p['bin_s'],p['bin_s'])
    grid=np.arange(0,p['horizon_s']+1e-8,p['curve_sample_s'])
    for side in ['N','W','E','all']:
        a=obs if side=='all' else obs[obs.exit_side==side]
        b=sim if side=='all' else sim[sim.exit_side==side]
        ta=a[a.status=='ok'].exit_s.to_numpy(float);tb=b[b.status=='ok'].exit_s.to_numpy(float)
        ca=np.histogram(ta,bins=bins)[0];cb=np.histogram(tb,bins=bins)[0]
        for i in range(len(bins)-1):rows.append(dict(exit_side=side,start_s=int(bins[i]),end_s=int(bins[i+1]),observed=int(ca[i]),simulated=int(cb[i]),error=int(cb[i]-ca[i])))
        for t in grid:curves.append(dict(exit_side=side,time_s=float(t),observed=int(sum(ta<=t)),simulated=int(sum(tb<=t))))
    return pd.DataFrame(rows),pd.DataFrame(curves)


def speed_profile(samples,extracted,p):
    """Time-weighted sampled speeds; these rows are NOT vehicle passage counts."""
    size=p['speed_profile_bin_s'];acc={}
    for z in extracted[extracted.status=='ok'].itertuples():
        g=samples[samples.trajectory==z.trajectory].sort_values('t')
        t=g.t.to_numpy(float);v=g.speed.to_numpy(float)
        cuts=np.r_[z.start_s,t[(t>z.start_s)&(t<z.exit_s)],z.exit_s]
        for a,b in zip(cuts[:-1],cuts[1:]):
            mids=[a,*np.arange((math.floor(a/size)+1)*size,b-1e-9,size),b]
            for aa,bb in zip(mids[:-1],mids[1:]):
                k=int(math.floor((aa+bb)/2/size));dt=bb-aa
                integral=float((np.interp(aa,t,v)+np.interp(bb,t,v))*.5*dt)
                for side in [z.exit_side,'all']:
                    key=(side,k);a0,b0=acc.get(key,(0.,0.));acc[key]=(a0+integral,b0+dt)
    rows=[]
    for side in ['N','W','E','all']:
        for k in range(math.ceil(p['horizon_s']/size)):
            integral,exposure=acc.get((side,k),(0.,0.))
            rows.append(dict(exit_side=side,start_s=k*size,end_s=(k+1)*size,
                             mean_speed_m_s=integral/exposure if exposure>0 else None,
                             vehicle_seconds=exposure))
    return pd.DataFrame(rows)


def evaluate_run(run_dir,output_dir=None,make_plots=True):
    run=Path(run_dir).resolve();p=load_protocol()
    out=Path(output_dir) if output_dir else run/'evaluation';out.mkdir(parents=True,exist_ok=True)
    cohort=pd.read_csv(ROOT/p['cohort']);plan=pd.read_csv(ROOT/p['input_plan']).set_index('trajectory')
    obs_samples,hashes,ref_key=observations(p)
    obs,obs_errors=extract(obs_samples,cohort,plan,p)
    if obs_errors:raise ValueError('Observed reference extraction failed: '+repr(obs_errors))
    # Cross-check the independent raw-data exit extraction against the cohort audit.
    assert max(abs(obs.exit_s.to_numpy()-cohort.exit_time_s.to_numpy()))<1e-6
    sim_samples,last=read_fcd(run/'simulation.fcd.xml')
    sim,sim_errors=extract(sim_samples,cohort,plan,p)
    errors=list(sim_errors)
    metadata=json.loads((run/'manifest.json').read_text('utf-8'))
    check=metadata.get('simulation_checks',{})
    if metadata.get('run_status')=='failed':errors.append(dict(trajectory='RUN',issues=['simulation_exception']))
    for field in ['collision_events','teleport_events']:
        if check.get(field):errors.append(dict(trajectory='RUN',issues=[field]))
        if field not in check:errors.append(dict(trajectory='RUN',issues=['missing_'+field+'_audit']))
    if check.get('input_vehicles')!=len(cohort) or check.get('completed')!=len(cohort):
        errors.append(dict(trajectory='RUN',issues=['route_or_insertion_incomplete']))
    if network_signature(run/'diagnostic.net.xml')!=network_signature(ROOT/p['reference_network']):
        errors.append(dict(trajectory='RUN',issues=['network_geometry_or_connectivity_changed']))
    if fixed_route_signature(run/'complete_cohort.rou.xml')!=fixed_route_signature(ROOT/'outputs/archive/south_only/sim/complete_cohort.rou.xml'):
        errors.append(dict(trajectory='RUN',issues=['fixed_vehicle_properties_or_routes_changed']))
    supplied=pd.read_csv(run/'input_states.csv').set_index('trajectory')
    try:pd.testing.assert_frame_equal(supplied.sort_index(),plan.sort_index(),check_exact=False,rtol=0,atol=1e-8)
    except AssertionError:errors.append(dict(trajectory='RUN',issues=['input_plan_changed']))
    model=metadata.get('calibration_model')
    if model:
        audit=pd.read_csv(run/'input_state_audit.csv')
        for key,column in [('tau','actual_tau_s'),('minGap','actual_min_gap_m'),('accel','actual_accel_m_s2'),('speedFactor','released_speed_factor')]:
            if column not in audit or len(audit)!=len(cohort) or not np.allclose(audit[column],model['parameters'][key],rtol=0,atol=1e-8):
                errors.append(dict(trajectory='RUN',issues=['requested_parameter_not_executed:'+key]))
    keys=['trajectory','kind','exit_side','movement','start_s']
    pair=obs.merge(sim,on=keys,suffixes=('_obs','_sim'),validate='one_to_one')
    for col in ['travel_time_s','stopped_time_s','stop_count','mean_speed_m_s']:
        pair[col+'_error']=pair[col+'_sim']-pair[col+'_obs']
    groups=grouped_metrics(pair);counts,curves=count_tables(obs,sim,p)
    def metric(kind,col,field='mae'):
        z=groups[(groups.kind==kind)&(groups.exit_side=='all')&(groups.metric==col)].iloc[0]
        return None if not bool(z.complete) else (None if pd.isna(z[field]) else float(z[field]))
    valid=not errors
    primary_counts=counts[counts.exit_side!='all']
    counts_error=float(abs(primary_counts.error).mean()) if valid else None
    aux=curves[curves.exit_side!='all']
    metrics=dict(entry_travel_time_mae_s=metric('entry','travel_time_s') if valid else None,
                 travel_time_bias_s=metric('entry','travel_time_s','bias') if valid else None,
                 travel_time_w1_s=metric('entry','travel_time_s','w1') if valid else None,
                 initial_remaining_time_mae_s=metric('initial','travel_time_s') if valid else None,
                 movement_30s_count_mae_veh=counts_error,
                 cumulative_count_mae_veh=float(abs(aux.simulated-aux.observed).mean()) if valid else None,
                 stopped_time_mae_s=metric('entry','stopped_time_s') if valid else None,
                 stop_count_mae=metric('entry','stop_count') if valid else None,
                 mean_speed_mae_m_s=metric('entry','mean_speed_m_s') if valid else None)
    objective=None
    scalar=p['scalar_objective']
    if valid and scalar['enabled']:
        assert set(scalar['weights'])==set(scalar['scales'])==set(p['primary_metrics'])
        assert all(w>=0 for w in scalar['weights'].values()) and abs(sum(scalar['weights'].values())-1)<1e-8
        assert all(s>0 for s in scalar['scales'].values())
        objective=float(sum(scalar['weights'][k]*metrics[k]/scalar['scales'][k] for k in p['primary_metrics']))
    pair.to_csv(out/'per_vehicle.csv',index=False,encoding='utf-8-sig')
    groups.to_csv(out/'metrics_by_group.csv',index=False,encoding='utf-8-sig')
    counts.to_csv(out/'counts_30s.csv',index=False,encoding='utf-8-sig')
    curves.to_csv(out/'cumulative_counts.csv',index=False,encoding='utf-8-sig')
    speed=speed_profile(obs_samples,obs,p).merge(speed_profile(sim_samples,sim,p),on=['exit_side','start_s','end_s'],suffixes=('_obs','_sim'))
    speed.to_csv(out/'speed_profiles.csv',index=False,encoding='utf-8-sig')
    # Inspectable brackets for initial vehicles and examples of each movement.
    examples=[*cohort[cohort.initial_at_083000].trajectory.head(2)]
    for side in ['N','W','E']:examples+=cohort[(cohort.exit_side==side)&(~cohort.initial_at_083000)].trajectory.head(2).tolist()
    spots=[]
    for source,samples,table in [('observed',obs_samples,obs),('simulated',sim_samples,sim)]:
        for ident in examples:
            row=table[table.trajectory==ident].iloc[0]
            if row.status!='ok':continue
            g=samples[samples.trajectory==ident].sort_values('t');i=int(np.searchsorted(g.t.to_numpy(),row.exit_s,side='left')-1)
            i=max(0,min(i,len(g)-2));a=g.iloc[i];b=g.iloc[i+1];gate=p['exit_gates'][row.exit_side]
            spots.append(dict(source=source,trajectory=ident,exit_side=row.exit_side,t0=a.t,t1=b.t,x0=a.x,y0=a.y,x1=b.x,y1=b.y,
                              axis=gate['axis'],gate_value=gate['value'],crossing_time_s=row.exit_s,
                              interpolation_fraction=(row.exit_s-a.t)/(b.t-a.t)))
    pd.DataFrame(spots).to_csv(out/'event_spot_checks.csv',index=False,encoding='utf-8-sig')
    with (run/'simulation.fcd.xml').open('r',encoding='utf-8') as f:header=f.read(2500)
    sumo_version=re.search(r'by Eclipse SUMO ([^\r\n]+)',header)
    result=dict(protocol_id=p['protocol_id'],protocol_sha256=sha(CONFIG/'protocol.json'),
                run_directory=str(run),valid=valid,signal_truth_verified=False,scope=p['scope'],
                expected_vehicles=len(cohort),entry_vehicles=int(sum(plan.kind=='entry')),initial_vehicles=int(sum(plan.kind=='initial')),
                observable_simulated_exits=int(sum(sim.status=='ok')),metrics=metrics,objective=objective,
                scalar_objective_status='disabled: weights/scales not reviewed' if not scalar['enabled'] else 'enabled',
                diagnostics=errors,reference_key=ref_key,source_hashes=hashes,
                run_hashes={name:sha(run/name) for name in ['simulation.fcd.xml','diagnostic.net.xml','complete_cohort.rou.xml','input_states.csv']},
                fcd_last_time_s=last,signal=metadata.get('signal'),model_run=metadata.get('calibration_model'),
                evaluator_sha256=sha(Path(__file__)),partial_group_metrics_note='Incomplete groups are explicitly flagged; partial values never become the primary score.')
    result['logs']={'sumo':str(run/'run.log'),'manifest':str(run/'manifest.json'),'metrics':str(out/'metrics.json'),'spot_checks':str(out/'event_spot_checks.csv')}
    result['code_sha256']={'evaluate.py':sha(HERE/'evaluate.py'),'plots.py':sha(HERE/'plots.py'),'run.py':sha(HERE.parent/'run.py'),'base_model.json':sha(CONFIG/'base_model.json')}
    result['runtime']=dict(python=sys.version.split()[0],numpy=np.__version__,pandas=pd.__version__,sumo=sumo_version.group(1).strip() if sumo_version else 'unknown')
    dump(out/'metrics.json',result)
    dump(out/'protocol_used.json',p)
    if make_plots:
        from plots import render_report
        render_report(out,pair,counts,curves,speed,result)
        result['visualizations']=[str(f) for f in sorted((out/'figures').glob('*')) if f.suffix in ['.png','.svg']]
        dump(out/'metrics.json',result)
    return result


def compare_existing():
    root=RESULTS/'version_comparison';root.mkdir(parents=True,exist_ok=True)
    results=[]
    for label,path in [('before_90s',ROOT/'outputs/archive/south_only/sim'),('after_rsm_candidate',ROOT/'outputs/archive/south_only/sim/signal_versions/after_signal_change')]:
        r=evaluate_run(path,root/label);results.append(dict(version=label,valid=r['valid'],**r['metrics']))
        print(label,json.dumps(r['metrics'],ensure_ascii=False),flush=True)
    pd.DataFrame(results).to_csv(root/'comparison.csv',index=False,encoding='utf-8-sig')
    links=''.join(f'<li><a href="{r["version"]}/report.html">{r["version"]}：指标与对比图</a></li>' for r in results)
    (root/'index.html').write_text('<!doctype html><meta charset="utf-8"><title>现有版本评价</title><h1>现有版本评价</h1><p>相同评价口径；信号及右转假设不同，不是跟驰标定前后实验。</p><ul>'+links+'</ul>'+pd.DataFrame(results).to_html(index=False),encoding='utf-8')
    return results


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--run-dir');ap.add_argument('--output-dir');ap.add_argument('--compare-existing',action='store_true');ap.add_argument('--no-plots',action='store_true');a=ap.parse_args()
    if a.compare_existing:compare_existing()
    elif a.run_dir:
        result=evaluate_run(a.run_dir,a.output_dir,not a.no_plots)
        print(json.dumps(dict(valid=result['valid'],metrics=result['metrics'],objective=result['objective']),ensure_ascii=False,indent=2))
    else:ap.error('Choose --compare-existing or --run-dir')
