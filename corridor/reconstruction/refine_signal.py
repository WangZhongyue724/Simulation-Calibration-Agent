"""Test northbound boundary repairs with archived clearances and split bounds."""

import itertools
import json
import os
from collections import defaultdict
import xml.etree.ElementTree as ET

import numpy as np
import pandas as pd

from corridor.reconstruction.build_corridor import raw_tracks, save
from corridor.reconstruction.infer_signal import (
    BASE, N_TICKS, REFERENCE, TICK, civil, classify, grid, replay_xml,
    road_links, scores, signal_matrix,
)
from corridor.reconstruction.review_inferred_signal import movement_review, phase_plot, validate
from src.calibration.evaluation.network_metrics import Network, project


FOLDER = BASE/'review/signal_refinement'
SOURCE = BASE/'review/signal_inference'
NETWORK = BASE/'network/corridor.net.xml'
TARGETS = {'J2':2,'J3':6,'J4':6}
TARGET = 'SN'
MAX_GREEN_CHANGE = 4.0
MAX_SIDE_LOSS = 1.0


def grouped_windows(frame):
    result=defaultdict(dict)
    for row in frame.itertuples(index=False):
        result[row.cycle_end_local_s][row.phase]=(row.start_local_s,row.end_local_s,
                                                  row.rsm_reported_duration_s,row.source_rsm_local_s)
    return dict(sorted(result.items()))


def edit_windows(base,ref,onset,tail,paired=False,target_phase=6):
    data={time:dict(phases) for time,phases in base.items()}
    clocks=list(data)
    clr={int(p):sum(v) for p,v in ref['phase_clearance_s'].items()}
    other_phase=8-target_phase
    leading_phase=1 if target_phase==2 else 5
    for i,t in enumerate(clocks):
        if target_phase not in data[t]:
            continue
        existing=base[t][target_phase]
        a,b,reported,source=existing
        prev=base[clocks[i-1]].get(target_phase) if i else None
        nxt=base[clocks[i+1]].get(target_phase) if i+1<len(clocks) else None
        first=prev is None or not np.isclose(prev[1],a)
        last=nxt is None or not np.isclose(nxt[0],b)
        a+=onset if first else 0
        tail_delta=tail if last else 0
        if paired and tail_delta and other_phase in data[t]:
            following=base[clocks[i+1]] if i+1<len(clocks) else {}
            first_side=[p for p in (3,4) if p in following]
            if any(np.isclose(following[p][0],base[t][p][1]) for p in (2,6) if p in following):
                tail_delta=0
            elif tail_delta>0 and first_side:
                span=sum(following[p][1]-following[p][0]+clr[p] for p in first_side)
                deadline=min(following[p][0] for p in (1,2,5,6) if p in following)
                # Limit each green extension to this cycle's actual available
                # clearance budget rather than forcing all cycles to move.
                if target_phase in following:
                    next_open=following[target_phase][0]+onset
                    if leading_phase in following:
                        next_open=max(next_open,following[leading_phase][1]+clr[leading_phase])
                    deadline=min([next_open]+[following[p][0] for p in (1,5,other_phase) if p in following])
                room=deadline-max(base[t][p][1]+clr[p] for p in (2,6))-span+MAX_SIDE_LOSS
                tail_delta=min(tail_delta,max(0,np.floor((room+1e-6)*TICK)/TICK))
            other=data[t][other_phase]
            data[t][other_phase]=(other[0],other[1]+tail_delta,*other[2:])
        b+=tail_delta
        if leading_phase in data[t]:
            a=max(a,data[t][leading_phase][1]+clr[leading_phase])
        if b-a<2 or abs((b-a)-(existing[1]-existing[0]))>MAX_GREEN_CHANGE+.001:
            return None
        data[t][target_phase]=(a,b,reported,source)
    for i,t in enumerate(clocks):
        phases=data[t]
        whole=sorted([p for p in (3,4) if p in phases],key=lambda p:phases[p][0])
        if not whole:
            continue
        prior=data[clocks[i-1]] if i else {}
        earliest=max((prior[p][1]+clr[p] for p in (2,6) if p in prior),default=phases[whole[0]][0])
        deadline=min((phases[p][0] for p in (1,2,5,6) if p in phases),default=t)
        duration=[phases[p][1]-phases[p][0] for p in whole]
        costs=[clr[p] for p in whole]
        span=sum(duration)+sum(costs)
        gap=max(0.,earliest+span-deadline)
        if gap>MAX_SIDE_LOSS+.001:
            return None
        current=phases[whole[0]][0]
        cursor=max(earliest,min(current,deadline-(span-gap)))
        for p,length,clearance in zip(whole,duration,costs):
            new=length-gap*length/sum(duration)
            if new<min(4.,length)-.001:
                return None
            _,_,reported,source=phases[p]
            phases[p]=(cursor,cursor+new,reported,source)
            cursor+=new+clearance
    return data


def timelines(windows,ref):
    green=np.zeros((9,N_TICKS),dtype=bool)
    yellow=np.zeros_like(green)
    for phases in windows.values():
        for p,(a,b,_,_) in phases.items():
            lo,hi=grid(a),grid(b)
            green[p,lo:hi]=True
    for p,clr in ref['phase_clearance_s'].items():
        p=int(p)
        for stop in np.flatnonzero(green[p,:-1]&~green[p,1:])+1:
            yellow[p,stop:stop+round(clr[0]*TICK)]=True
        yellow[p]&=~green[p]
    return green,yellow


def clearance_ok(state,links,foes,ref):
    protected=state=='G'
    moving=np.isin(state,['G','g'])
    amber=state=='y'
    begin=int(grid(8*3600+28*60))
    end=int(grid(9*3600))
    protected=protected[begin:end]
    moving=moving[begin:end]
    amber=amber[begin:end]
    for i,link in enumerate(links):
        opposing=np.flatnonzero(foes[i])
        if not len(opposing):
            continue
        if (protected[:,i]&protected[:,opposing].any(axis=1)).any():
            return False
        active=moving[:,opposing].any(axis=1)
        if (amber[:,i]&active).any():
            return False
        ends=np.flatnonzero(amber[:-1,i]&~amber[1:,i])+1
        minimum=min(ref['phase_clearance_s'][str(p)][1] for p in ref['movement_phase'][link['movement']])
        if any(active[t:t+round(minimum*TICK)].any() for t in ends):
            return False
    return True


def evidence(events,movement=TARGET):
    nonright=events.loc[~events.right_turn]
    target=nonright.loc[nonright.movement.eq(movement)]
    not_target=nonright.loc[~nonright.movement.eq(movement)]
    leads=target.lead_error_s.dropna()
    return {'target_red':int(target.candidate_color.eq('red').sum()),
            'target_total':len(target),'other_red':int(not_target.candidate_color.eq('red').sum()),
            'target_head_mae':float(leads.abs().mean()) if len(leads) else None,
            'target_head_samples':int(len(leads))}


def objective(row):
    lead=row['target_head_mae'] if row['target_head_mae'] is not None else 12.
    return row['target_red']+row['other_red']+1.5*lead


def edit_protected_left(base,ref,onset,tail):
    """Move the phase 1 boundaries while preserving the phase 2 end."""
    clearance={int(p):sum(v) for p,v in ref['phase_clearance_s'].items()}
    result={cycle:dict(phases) for cycle,phases in base.items()}
    for phases in result.values():
        if 1 not in phases:
            continue
        start,end,*metadata=phases[1]
        prior_side_end=max((phases[p][1]+clearance[p] for p in (3,4) if p in phases),
                           default=-np.inf)
        new_start=max(start+onset,prior_side_end)
        new_end=end+tail
        if new_end-new_start<2 or abs((new_end-new_start)-(end-start))>MAX_GREEN_CHANGE+.001:
            return None
        phases[1]=(new_start,new_end,*metadata)
        if 2 in phases:
            through_start,through_end,*through_metadata=phases[2]
            new_through_start=max(through_start,new_end+clearance[1])
            if new_through_start-through_start>MAX_SIDE_LOSS+.001 or through_end-new_through_start<2:
                return None
            phases[2]=(new_through_start,through_end,*through_metadata)
    return result


def preserves_other_movements(before,after,target):
    def counts(frame):
        mask=~frame.right_turn&frame.movement.ne(target)&frame.candidate_color.eq('red')
        return frame.loc[mask].groupby('movement').size()
    delta=counts(after).subtract(counts(before),fill_value=0)
    return not delta.gt(0).any()


def test_protected_left(base,ref,links,foes,audit,before):
    movement='NE'
    original={name:evidence(frame,movement) for name,frame in before.items()}
    tested=[]
    passed=[]
    offsets=np.arange(-2.,2.5,.5)
    for onset,tail in itertools.product(offsets,repeat=2):
        if onset==tail==0:
            continue
        proposal=edit_protected_left(base,ref,onset,tail)
        if proposal is None:
            continue
        green,yellow=timelines(proposal,ref)
        if not clearance_ok(signal_matrix(green,yellow,ref,links,foes),links,foes,ref):
            continue
        examined=audit(green,yellow)
        metrics={name:evidence(frame,movement) for name,frame in examined.items()}
        gain=objective(original['fit'])-objective(metrics['fit'])
        leads_ok=all(original[name]['target_head_mae'] is None or
                     (value['target_head_mae'] is not None and
                      value['target_head_mae']<=original[name]['target_head_mae']+.25)
                     for name,value in metrics.items())
        other_ok={name:preserves_other_movements(before[name],frame,movement)
                  for name,frame in examined.items()}
        row={'onset_s':onset,'tail_s':tail,'training_gain':gain,
             **{f'{name}_{key}':value for name,stats in metrics.items() for key,value in stats.items()},
             **{f'{name}_other_movements_ok':ok for name,ok in other_ok.items()}}
        tested.append(row)
        if gain>1e-8 and other_ok['fit'] and leads_ok:
            passed.append((gain,onset,tail,proposal,green,yellow,examined,metrics,other_ok))
    selected=None
    if passed:
        best=max(passed,key=lambda item:(item[0],-abs(item[1])-abs(item[2])))
        if (best[7]['later_recording']['target_red']<original['later_recording']['target_red']
                and best[8]['later_recording']):
            selected=best
    return selected,tested,original


def serial_rows(junction,windows):
    for cycle,phases in windows.items():
        for p,(a,b,g,source) in phases.items():
            yield dict(junction=junction,cycle_end_local_s=cycle,source_rsm_local_s=source,
                       phase=p,start_local_s=a,end_local_s=b,rsm_reported_duration_s=g,
                       candidate_green_s=b-a)


def recheck_exit_evidence():
    table=pd.read_csv(SOURCE/'crossing_signal_audit.csv')
    table=table.loc[table.window.eq('later_recording')&table.candidate_color.eq('red')&
                    table.junction.add(table.movement).isin(['J1NS','J2SN','J2NE'])]
    obs=raw_tracks()
    obs['local_s']=civil(obs.global_time)
    links,_=road_links(NETWORK)
    net=Network(NETWORK)
    rows=[]
    for event in table.itertuples():
        link=links[event.junction][0][event.link_index]
        trace=obs.loc[obs.recording.eq(event.recording)&obs.vehicle_id.eq(event.vehicle_id)&
                      obs.local_s.between(event.local_s,event.local_s+110)].sort_values('frame_id')
        xy=trace[['x','y']].to_numpy()
        confirmed=[]
        options={x['dst'] for x in links[event.junction][0]}
        for edge in sorted(options):
            for lane in net.edges[edge].values():
                distance,lateral=project(xy,net.lanes[lane][1])
                nearby=(distance>=1.5)&(distance<=22)&(lateral<=1.5)
                steps=np.flatnonzero(nearby[:-1]&nearby[1:]&(np.diff(distance)>.05)&
                                     trace.frame_id.diff().iloc[1:].eq(1).to_numpy())
                if len(steps)>=4 and any(len(block)>=4 for block in np.split(steps,
                                                                            np.flatnonzero(np.diff(steps)>1)+1)):
                    confirmed.append(edge)
                    break
        rows.append({'junction':event.junction,'movement':event.movement,'vehicle_id':event.vehicle_id,
                     'local_s':event.local_s,'mapped_exit_within_original_window':event.exit_verified,
                     'expected_exit':link['dst'],'matching_raw_exit_observed':link['dst'] in confirmed,
                     'raw_exit_candidates':'|'.join(confirmed)})
    pd.DataFrame(rows).to_csv(FOLDER/'exit_evidence_recheck.csv',index=False)


def run():
    FOLDER.mkdir(exist_ok=True)
    phase=pd.read_csv(SOURCE/'inferred_phase_timeline.csv')
    cfg=json.loads(REFERENCE.read_text('utf-8'))
    info=json.loads((SOURCE/'signal_inference_summary.json').read_text('utf-8'))
    rules=cfg['search']
    events=pd.read_csv(SOURCE/'observed_stopline_crossings.csv')
    recordings=info['recordings']
    link_data,_=road_links(NETWORK)
    summaries={}
    candidates=[]
    updated_windows=[]
    updated_audit=[]
    states={}
    protected_left={}
    for j,ref in cfg['junctions'].items():
        views={k:events.loc[events.junction.eq(j)&events.recording.eq(r)]
               for k,r in zip(('fit','later_recording'),recordings)}
        base=grouped_windows(phase.loc[phase.junction.eq(j)])
        old_green,old_yellow=timelines(base,ref)
        def audit(g,y):
            return {name:classify(view,g,y,ref,rules['red_edge_tolerance_s'],rules['start_response_s'])
                    for name,view in views.items()}
        old=audit(old_green,old_yellow)
        original={name:evidence(value) for name,value in old.items()}
        best=(base,old_green,old_yellow,old)
        selected=(0.,0.)
        disposition='same_program_unresolved_evidence' if j not in TARGETS else 'baseline_retained'
        links,foes=link_data[j]
        if j in TARGETS:
            viable=[]
            for onset,tail,paired in itertools.product(np.arange(-2,3,.5),np.arange(-1,4.5,.5),(False,True)):
                if onset==tail==0:
                    continue
                if not tail and paired:
                    continue
                proposal=edit_windows(base,ref,onset,tail,paired,TARGETS[j])
                if proposal is None:
                    continue
                green,yellow=timelines(proposal,ref)
                state=signal_matrix(green,yellow,ref,links,foes)
                if not clearance_ok(state,links,foes,ref):
                    continue
                examined=audit(green,yellow)
                fit=evidence(examined['fit'])
                check=evidence(examined['later_recording'])
                gain=objective(original['fit'])-objective(fit)
                candidates.append(dict(junction=j,onset_s=onset,tail_s=tail,paired_tail=paired,training_gain=gain,
                                       **{'fit_'+k:v for k,v in fit.items()},
                                       **{'check_'+k:v for k,v in check.items()}))
                if gain>1e-8 and fit['other_red']<=original['fit']['other_red']:
                    viable.append((gain,onset,tail,paired,proposal,green,yellow,examined))
            if viable:
                gain,onset,tail,paired,proposal,green,yellow,examined=max(viable,key=lambda v:(v[0],-abs(v[1])-abs(v[2])))
                check=evidence(examined['later_recording'])
                baseline=original['later_recording']
                lead=check['target_head_mae']
                lead_base=baseline['target_head_mae']
                if (check['target_red']<baseline['target_red'] and check['other_red']<=baseline['other_red']
                        and (lead_base is None or (lead is not None and lead<=lead_base+.25))):
                    best=(proposal,green,yellow,examined)
                    selected=(onset,tail)
                    disposition='development_candidate_improved'
                else:
                    disposition='best_fit_rejected_on_later_recording'
        if j=='J2':
            left,review,left_baseline=test_protected_left(best[0],ref,links,foes,audit,best[3])
            pd.DataFrame(review).to_csv(FOLDER/'j2_protected_left_candidates.csv',index=False)
            protected_left={'feasible_candidates':len(review),'before':left_baseline,
                            'disposition':'baseline_retained'}
            if left is not None:
                _,left_onset,left_tail,proposal,green,yellow,examined,metrics,_=left
                best=(proposal,green,yellow,examined)
                protected_left.update(disposition='development_candidate_improved',
                                      onset_s=left_onset,tail_s=left_tail,after=metrics)
        windows,green,yellow,examined=best
        states[j]=signal_matrix(green,yellow,ref,links,foes)
        updated_windows.extend(serial_rows(j,windows))
        updated_audit.extend(rows.assign(window=name) for name,rows in examined.items())
        summaries[j]={'disposition':disposition,'northbound_signal_phase':TARGETS.get(j),
                      'northbound_opening_adjustment_s':selected[0],
                      'northbound_closing_adjustment_s':selected[1],
                      'tail_adjustment_is_cycle_capped_and_paired':bool(
                          disposition=='development_candidate_improved' and paired),
                      'before':{name:scores(value,None) for name,value in old.items()},
                      'after':{name:scores(value,None) for name,value in examined.items()},
                      'target_before':original,
                      'target_after':{name:evidence(value) for name,value in examined.items()}}
    pd.DataFrame(candidates).to_csv(FOLDER/'feasible_candidates.csv',index=False)
    pd.DataFrame(updated_windows).to_csv(FOLDER/'inferred_phase_timeline.csv',index=False)
    pd.concat(updated_audit).to_csv(FOLDER/'crossing_signal_audit.csv',index=False)
    movement_review(FOLDER).to_csv(FOLDER/'crossing_audit_by_movement.csv',index=False)
    replay_xml(FOLDER/'refined_programs.add.xml',states,recordings)
    for period in (1,2):
        tag=f'inferred_period_{period}'
        root=ET.parse(FOLDER/'refined_programs.add.xml').getroot()
        for program in list(root):
            if program.get('programID')!=tag:
                root.remove(program)
        save(root,FOLDER/f'period{period}.add.xml')
    (FOLDER/'refinement_summary.json').write_text(json.dumps(
        {'evidence':'development_comparison_not_measured_lamp_states','junctions':summaries,
         'j2_protected_left':protected_left,
         'max_side_green_loss_per_cycle_s':MAX_SIDE_LOSS},indent=2),encoding='utf-8')
    os.environ['SUMO_HOME']='C:/Program Files (x86)/SUMO'
    validate(FOLDER,NETWORK)
    phase_plot(FOLDER)
    recheck_exit_evidence()


if __name__=='__main__':
    run()
