"""Independently audit input, clock and metric alignment for the 12 release."""
from datetime import datetime, timezone
import json
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from compare_four_approaches import gate
import sys
from pathlib import Path

_REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_REPO / 'src/calibration/evaluation'))

from evaluate import ROOT, crossing, read_fcd, sha

RUN = ROOT/'outputs/experiments/four_approaches_north_queue_revision/sim'
BASE = ROOT / 'outputs/experiments/four_approaches_min_gap/sim'
EVAL = ROOT/'outputs/experiments/four_approaches_north_queue_revision/eval'


def raw_alignment(observed, audit, origin):
    cols = ['vehicle_id','frame_id','global_time','global_x','global_y','v_vel','v_length','v_width','lane_id']
    raw = pd.read_csv(ROOT/'data/raw/trajectories.csv',usecols=cols)
    raw = raw[(raw.global_time-100*raw.frame_id==1118935679900) & raw.vehicle_id.isin(observed.vehicle_id)]
    requested = audit.tick.mul(100).add(origin)
    raw = raw.assign(trajectory='S1-'+raw.vehicle_id.astype(str))
    raw = raw[raw.global_time>=raw.trajectory.map(requested)].sort_values(['global_time','trajectory'])
    assert len(raw)==len(observed)
    columns=['trajectory','frame_id','global_time','v_vel','v_length','v_width','lane_id']
    pd.testing.assert_frame_equal(raw[columns].reset_index(drop=True),observed[columns].reset_index(drop=True))
    tf=json.loads((ROOT/'configs/network/coordinate_transform.json').read_text('utf-8'))
    xy=(raw[['global_x','global_y']].to_numpy()-tf['global_origin_ft'])@np.array(tf['matrix'])+tf['sumo_offset_m']
    delta=float(np.max(np.abs(xy-observed[['x','y']].to_numpy())))
    assert delta<1e-7
    return {'raw_s1_samples':len(raw),'max_saved_coordinate_rounding_m':delta}


def first_state_checks(audit, observed, simulated, origin):
    first_observed=observed.groupby('trajectory',sort=False).first().reindex(audit.index)
    first_sim=simulated.groupby('trajectory',sort=False).first().reindex(audit.index)
    assert np.allclose(first_observed.global_time,audit.tick*100+origin,rtol=0,atol=0)
    assert np.allclose(first_observed[['x','y']],audit[['x','y']],rtol=0,atol=1e-7)
    assert np.allclose(first_observed.v_vel*.3048,audit.speed_m_s,rtol=0,atol=1e-7)
    assert np.allclose(first_sim.t,audit.actual_input_time_s,rtol=0,atol=1e-7)
    assert np.allclose(first_sim[['x','y','speed']],audit[['actual_x','actual_y','actual_speed_m_s']],rtol=0,atol=1e-7)
    assert (audit.vehicle_class==audit.actual_vehicle_class).all()
    assert np.allclose(audit[['length_m','width_m']],audit[['actual_length_m','actual_width_m']],rtol=0,atol=1e-7)
    first_ids=set(simulated.loc[simulated.t==0,'trajectory'])
    assert first_ids==set(audit[audit.kind=='initial'].index)
    return {'initial_n':len(first_ids),'same_coordinate_and_speed_initial_n':int(
            (audit.loc[list(first_ids),'placement']=='exact_snapshot').sum())}


def signal_and_network(run):
    nets=[ET.parse(folder/'diagnostic.net.xml').getroot() for folder in (BASE,run)]
    old,new=nets
    def elements(net, path):
        return [ET.tostring(item) for item in net.findall(path)]
    assert elements(old,"./connection[@tl='J2']")==elements(new,"./connection[@tl='J2']")
    assert elements(old,"./tlLogic[@id='J2']")==elements(new,"./tlLogic[@id='J2']")
    assert (run/'candidate_tls_timeline.csv').read_bytes()==(BASE/'candidate_tls_timeline.csv').read_bytes()
    assert (run/'complete_cohort.csv').read_bytes()==(BASE/'complete_cohort.csv').read_bytes()
    types=[ET.parse(folder/'complete_cohort.rou.xml').getroot() for folder in (BASE,run)]
    assert elements(types[0],'vType')==elements(types[1],'vType')
    actual=pd.read_csv(run/'actual_signal_states.csv')
    intended=pd.read_csv(run/'candidate_tls_timeline.csv')
    t=actual.time_s.to_numpy()
    assert np.allclose(np.diff(t),.1,rtol=0,atol=1e-7)
    starts=intended.start_s.to_numpy()
    state_indices=np.searchsorted(starts,t,side='right')-1
    mismatch=t[actual.state.to_numpy()!=intended.state.to_numpy()[state_indices]]
    deviation=np.min(np.abs(mismatch[:,None]-starts[None,:]),axis=1)
    assert (deviation<=.100001).all()
    return {'unchanged_j2_signal_and_vtypes':True,'signal_samples':len(t),
            'boundary_convention_signal_samples':len(mismatch),
            'max_distance_to_signal_transition_s':float(max(deviation,default=0))}


def outlet_and_metric_checks(meta, observed, simulated, pairs, origin):
    pd.testing.assert_series_equal(pairs.observed_request_to_exit_s,
        pairs.observed_exit_s-pairs.input_request_s,check_names=False,rtol=0,atol=.00011)
    pd.testing.assert_series_equal(pairs.simulated_request_to_exit_s,
        pairs.simulated_exit_s-pairs.input_request_s,check_names=False,rtol=0,atol=.00011)
    obs=observed.assign(t=(observed.global_time-origin)/1000).sort_values('t').groupby('trajectory')
    sim=simulated.sort_values('t').groupby('trajectory')
    legacy={side:gate(spec) for side,*spec in meta['legacy_south_exit_gates']}
    normal={side:gate(row['exit']) for side,row in meta['gates'].items()}
    alternate=[]
    for car in pairs.itertuples():
        spec=legacy[car.exit_side] if car.approach=='S' else normal[car.exit_side]
        starts=car.input_request_s
        ground=obs.get_group(car.trajectory)
        model=sim.get_group(car.trajectory)
        a,b=(crossing(samples,spec,start=starts) for samples in (ground,model))
        assert abs(a-car.observed_exit_s)<.000051 and abs(b-car.simulated_exit_s)<.000051
        # Sensitivity only: unify east/west exits across origins.
        if car.approach=='S' and car.exit_side in ('E','W'):
            common=normal[car.exit_side]
            ta,tb=(crossing(samples,common,start=starts) for samples in (ground,model))
            alternate.append({'trajectory':car.trajectory,'exit_side':car.exit_side,
                              'current_error_s':b-a,'common_gate_error_s':np.nan if ta is None or tb is None else tb-ta})
    alternate=pd.DataFrame(alternate)
    alternate.to_csv(EVAL/'south_turn_common_gate_sensitivity.csv',index=False,float_format='%.4f')
    compatible=alternate.dropna()
    previous=pd.read_csv(ROOT/'outputs/experiments/four_approaches_min_gap/eval/per_vehicle.csv').set_index('trajectory')
    current=pairs.set_index('trajectory')
    same_motion=current.index[current.valid_motion_pair & previous.valid_motion_pair]
    common_motion={}
    for metric in ('stopped_time_s','mean_speed_m_s'):
        common_motion[metric]={}
        for name, frame in [('11',previous),('12',current)]:
            errors=(frame.loc[same_motion,'simulated_'+metric]-frame.loc[same_motion,'observed_'+metric])
            common_motion[metric][name]=float(errors.abs().mean())
    return {'matching_exit_times_n':len(pairs),'same_motion_pair_count_across_versions':len(same_motion),
            'common_motion_pair_mae':common_motion,
            'south_turn_common_gate_pairs':len(compatible),'south_turn_current_gate_mae_s':float(
                compatible.current_error_s.abs().mean()),'south_turn_common_gate_mae_s':float(
                compatible.common_gate_error_s.abs().mean())}


def main():
    meta=json.loads((RUN/'manifest.json').read_text('utf-8'))
    origin=meta['simulation_time_origin_unix_ms']
    audit=pd.read_csv(RUN/'input_state_audit.csv').set_index('trajectory')
    fcd,_=read_fcd(RUN/'simulation.fcd.xml')
    observed=pd.read_csv(RUN/'post_entry_observed_trajectories.csv')
    pairs=pd.read_csv(EVAL/'per_vehicle.csv')
    expected=set(pd.read_csv(RUN/'complete_cohort.csv').trajectory)
    assert expected==set(audit.index)==set(pairs.trajectory)==set(fcd.trajectory)==set(observed.trajectory)
    manifest=json.loads((EVAL/'evaluation_manifest.json').read_text('utf-8'))
    assert all(sha(RUN/name)==expected for name,expected in manifest['sources_sha256'].items())
    assert sha(ROOT/meta['video']['workspace_path'])==meta['video']['sha256']
    assert meta['video']['fps']==10 and meta['video']['speedup']==4
    assert meta['video']['real_seconds_shown']==(meta['video']['frames']-1)*.4
    checks={'clock_origin_utc':datetime.fromtimestamp(origin/1000,timezone.utc).isoformat(),
            'vehicle_ids_matched':len(expected)}
    checks.update(raw_alignment(observed,audit,origin))
    checks.update(first_state_checks(audit,observed,fcd,origin))
    checks.update(signal_and_network(RUN))
    checks.update(outlet_and_metric_checks(meta,observed,fcd,pairs,origin))
    groups=audit.groupby(['approach','placement']).agg(
        n=('kind','size'), max_delay_s=('insertion_delay_s','max'),
        max_position_shift_m=('position_error_m','max'),max_speed_change_m_s=('speed_error_m_s','max'))
    groups.to_csv(EVAL/'input_alignment_by_group.csv',float_format='%.6f')
    checks['input_source_counts']=audit.input_source.value_counts().to_dict()
    checks['paired_motion_n']=int(pairs.valid_motion_pair.sum())
    checks['paired_time_n']=int(pairs.valid_time_pair.sum())
    (EVAL/'alignment_audit.json').write_text(json.dumps(checks,indent=2),encoding='utf-8')
    print(json.dumps(checks,indent=2))


if __name__=='__main__':
    main()
