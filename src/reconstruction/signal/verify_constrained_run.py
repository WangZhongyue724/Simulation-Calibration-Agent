"""Audit unresolved observations and the generated candidate; never declares truth."""
from pathlib import Path
import csv,json,sys,hashlib
import pandas as pd
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
P=ROOT/'outputs/experiments/signal_evidence/eval'
OUT=ROOT/'outputs/archive/south_only/sim/signal_versions/after_signal_change'
sys.path.insert(0,str(ROOT/'src/simulation'))
from make_comparison import get_data,T0


def save(name,rows):
    with (P/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)


def main():
    d=get_data().sort_values(['vehicle_id','global_time'])
    events=pd.read_csv(P/'end_reference_event_audit.csv')
    anomalies=events[events.candidate_color=='red_candidate']
    gates={'S':('y',106.3,1),'N':('y',147.4,-1),'E':('x',20,-1),'W':('x',-25,1)}
    rows=[]
    for z in anomalies.itertuples():
        ident=int(z.trajectory.split('-')[1]);g=d[d.vehicle_id==ident].copy()
        g['t']=(g.global_time-T0)/1000
        window=g[(g.t>=z.t)&(g.t<=z.exit_time_s)]
        stop=(window.v_vel*.3048<.5)
        waiting=float(stop.sum()*.1)
        axis,line,sign=gates[z.side]
        committed=window[(sign*(window[axis]-line)>=6)&(window.v_vel*.3048>2)]
        six=float(committed.t.iloc[0]) if len(committed) else None
        persistent=waiting>=5
        rows.append(dict(trajectory=z.trajectory,phase=z.phase,original_crossing_s=z.t,
                         original_speed_m_s=z.speed_m_s,observed_exit_s=z.exit_time_s,
                         elapsed_to_exit_s=z.exit_time_s-z.t,
                         low_speed_below_0_5m_s_after_gate_s=waiting,
                         diagnostic_six_m_downstream_time_s=six,
                         conclusion='Crossing followed by prolonged low-speed waiting; not an immediate discharge event' if persistent
                         else 'Still unresolved: near-switch/position uncertainty or actual late passage; no direct lamp observation',
                         retained=True))
    save('nine_anomaly_followup.csv',rows)
    intervals=pd.read_csv(OUT/'inferred_tls_timeline.csv')
    actual=pd.read_csv(OUT/'actual_signal_states.csv')
    cuts=intervals.start_s.to_numpy();mismatches=[]
    for z in actual.itertuples():
        i=np.searchsorted(cuts,z.time_s,side='right')-1
        expected=intervals.state.iloc[i]
        if z.state!=expected:
            distance=float(np.min(abs(cuts-z.time_s)))
            mismatches.append(dict(time=z.time_s,distance_to_boundary=distance))
    assert all(z['distance_to_boundary']<=.100001 for z in mismatches),mismatches[:10]
    a=pd.read_csv(OUT/'input_states.csv');b=pd.read_csv(ROOT/'outputs/archive/south_only/sim/input_states.csv')
    pd.testing.assert_frame_equal(a,b)
    net=ROOT/'configs/network/j2.net.xml'
    result=dict(status='CONSTRAINED_RECONSTRUCTION_NOT_VERIFIED_GROUND_TRUTH',
                video_trajectory_alignment=dict(coarse_video_zero_sim_s=-120,
                  evidence='65 moving-vehicle anchors; 44 static registration inliers; identity overlays at 10 times',
                  subsecond_alignment_unique=False,readable_signal_transitions=0),
                nine_events_retained=len(rows),prolonged_waiting_cases=sum('prolonged' in z['conclusion'] for z in rows),
                direct_signal_validation_passed=False,
                same_101_input_plans_as_before=True,
                actual_signal_samples=len(actual),boundary_quantization_mismatches=len(mismatches),
                max_boundary_mismatch_distance_s=max([z['distance_to_boundary'] for z in mismatches],default=0),
                modeled_signal_follows_candidate_within_one_simulation_step=True,
                official_network_sha256=hashlib.sha256(net.read_bytes()).hexdigest(),
                release_label='RSM-constrained candidate; unknowns bounded and declared; not actual signal truth')
    (P/'constrained_run_verification.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2))
    print(pd.DataFrame(rows)[['trajectory','low_speed_below_0_5m_s_after_gate_s','diagnostic_six_m_downstream_time_s']].to_string(index=False))


if __name__=='__main__':main()
