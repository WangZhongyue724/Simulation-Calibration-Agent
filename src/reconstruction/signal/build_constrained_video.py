"""Generate a separately labelled constrained reconstruction, never measured SPaT."""
from pathlib import Path
import json,csv,sys,shutil,hashlib,math
import xml.etree.ElementTree as ET
import numpy as np
import pandas as pd
ROOT=Path(__file__).resolve().parents[3]
P=ROOT/'outputs/experiments/signal_evidence/eval'
BASE=ROOT/'outputs/archive/south_only/sim'
OUT=BASE/'signal_versions/after_signal_change'
sys.path.insert(0,str(ROOT/'src/simulation'));sys.path.insert(0,str(ROOT/'src/reconstruction/demand'))
import make_comparison as core
import initialize_observed as init


def savecsv(name,rows):
    with (OUT/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def build():
    OUT.mkdir(exist_ok=True,parents=True)
    before=ROOT/'outputs/videos/01_before_90s_assumed_signal.mp4'
    assert sha(before)=='c9912df0feb462b74490ef0ca9b41d2acc8a1d2f8826d0de168cb9643ba61165'
    rows=pd.read_csv(P/'selected_rsm_records.csv').to_dict('records')
    phases=[1,2,3,4,5,6,8];adjustments=[];intervals=[]
    for row in rows:
        active=[p for p in phases if row[f'p{p}']>0]
        raw=np.array([row[f'p{p}'] for p in active],float)
        ew=5.9*sum(p in active for p in [3,4])
        A=np.array([[int(p in [1,2,3,4]) for p in active],
                    [int(p in [5,6,3,4]) for p in active],
                    [1 if p==8 else -1 if p in [3,4] else 0 for p in active]],float)
        b=np.array([100-5.4-ew-(4 if 1 in active else 0),
                    100-5.4-ew-(4 if 5 in active else 0),ew-5.9])
        x=raw+A.T@np.linalg.solve(A@A.T,b-A@raw)
        assert max(abs(x-raw))<=.50000001
        assert max(abs(A@x-b))<1e-9
        g=dict(zip(active,x))
        for p in phases:
            g.setdefault(p,0.)
            adjustments.append(dict(RSM_TIME=row['time'],phase=p,reported_green_s=row[f'p{p}'],
                                    derived_green_s=g[p],correction_s=g[p]-row[f'p{p}'],
                                    status='CANDIDATE_ROUNDING_ASSUMPTION_NOT_MEASURED'))
        # Undo the legacy +26s in the source export, then apply the -28s prior.
        end=float(row['t'])-26-28
        ns_start=end-g[2]-4-g[1]
        assert abs(ns_start-(end-g[6]-(4+g[5] if g[5]>0 else 0)))<1e-8
        ew_start=end-100+5.4
        a=ew_start
        for p in [3,4]:
            if g[p]>0:
                intervals.append(dict(RSM_TIME=row['time'],phase=p,start=a,green_end=a+g[p],yellow_end=a+g[p]+3.5))
                a+=g[p]+5.9
        assert abs(a-ns_start)<1e-8
        intervals.append(dict(RSM_TIME=row['time'],phase=8,start=ew_start,green_end=ew_start+g[8],yellow_end=ew_start+g[8]+3.5))
        for p,through in [(1,2),(5,6)]:
            if g[p]>0:
                intervals.append(dict(RSM_TIME=row['time'],phase=p,start=ns_start,
                                      green_end=ns_start+g[p],yellow_end=ns_start+g[p]+3))
            intervals.append(dict(RSM_TIME=row['time'],phase=through,start=end-g[through],green_end=end,yellow_end=end+3.9))
    savecsv('green_reconciliation.csv',adjustments)
    savecsv('inferred_phase_intervals.csv',intervals)
    def phase_color(p,t):
        for r in intervals:
            if r['phase']==p:
                if r['start']<=t<r['green_end']:return 'G'
                if r['green_end']<=t<r['yellow_end']:return 'y'
        return 'r'
    # Right-turn-on-red is NOT assumed. Own green and documented overlap parent
    # permit minor green; lane-level implementation remains an explicit unknown.
    ordinary={1:6,2:6,3:6,4:1,5:1,7:3,8:3,11:2,12:2,13:2,14:5,15:5,17:4,18:4,19:4}
    right={0:[6],6:[3,1],9:[2,3],10:[2,3],16:[4]}
    def state(t):
        colors={p:phase_color(p,t) for p in phases}
        ns=any(colors[p]!='r' for p in [1,2,5,6]);ew=any(colors[p]!='r' for p in [3,4])
        assert not (ns and ew),f'Conflicting barriers at {t}'
        assert not(colors[1]!='r' and colors[2]!='r')
        assert not(colors[5]!='r' and colors[6]!='r')
        s=['r']*20
        for link,p in ordinary.items():s[link]=colors[p]
        for link,parents in right.items():
            c=[colors[p] for p in parents]
            s[link]='g' if 'G' in c else 'y' if 'y' in c else 'r'
        return ''.join(s)
    cuts=sorted({0.,900.,*[round(r[k],7) for r in intervals for k in ['start','green_end','yellow_end'] if 0<r[k]<900]})
    timeline=[]
    for a,b in zip(cuts,cuts[1:]):
        s=state((a+b)/2)
        if timeline and timeline[-1]['state']==s:timeline[-1]['end_s']=b
        else:timeline.append(dict(start_s=a,end_s=b,state=s))
    savecsv('inferred_tls_timeline.csv',timeline)
    net=ET.parse(BASE/'diagnostic.net.xml');tls=net.getroot().find('tlLogic')
    assert tls.get('id')=='J2'
    tls.set('programID','RSM_CONSTRAINED_UNVERIFIED');tls.set('offset','0')
    for child in list(tls):tls.remove(child)
    for i,z in enumerate(timeline):
        ET.SubElement(tls,'phase',duration=f"{z['end_s']-z['start_s']:.7f}",state=z['state'],name=f'CANDIDATE_{i}')
    ET.indent(net,space='  ');net.write(OUT/'diagnostic.net.xml',encoding='utf-8',xml_declaration=True)
    source=ET.parse(BASE/'diagnostic.net.xml').getroot()
    def signature(e):return (e.tag,tuple(sorted(e.attrib.items())),tuple(signature(c) for c in e))
    assert [signature(e) for e in source if e.tag!='tlLogic']==[signature(e) for e in net.getroot() if e.tag!='tlLogic'],'Geometry or connectivity changed'
    for name in ['comparison.sumocfg','complete_cohort.rou.xml','complete_cohort.csv','observed_trajectories.csv']:
        shutil.copy2(BASE/name,OUT/name)
    meta=json.loads((BASE/'manifest.json').read_text('utf-8'))
    for k in ['video','simulation_checks','artifacts_sha256','verification']:meta.pop(k,None)
    meta.update(version='RSM-constrained-unverified-signal-v1',
                signal='100s RSM-constrained reconstruction; -28s clock prior; end-of-2/6 reference INFERRED',
                status='受约束的信号重建试验；不是已核验真实灯色',
                signal_unknowns={'clock_delta_s':{'candidate':-28,'status':'historical approximate prior; not independently measured'},
                                 'TIME_semantics':'end of coordinated green, inferred',
                                 'reported_integer_greens':'round-to-nearest +/-0.5s assumption; constrained reconciliation, not raw edits',
                                 'right_turns':'conservative: own phase/documented overlap parent minor green; no turn on red; lane-specific details unverified',
                                 'pedestrians':'p8 duration constrains barrier; no pedestrian agents or pedestrian interaction'},
                green_reconciliation_max_abs_s=max(abs(z['correction_s']) for z in adjustments),
                source_rsm_sha256=sha(ROOT/'data/external/signal_archive/RSM088-061605.txt'),
                baseline_video_sha256=sha(before),safe_to_call_measured_signal=False,
                generation_script=str(Path(__file__).relative_to(ROOT)))
    meta['limitations']+=['历史灯色未直接读出；当前是受约束待估信号，不能声称真实信号完全一致',
                         '整数绿灯取整假设未获历史格式手册确认；推导绿灯与原列最多相差0.48秒',
                         '红灯右转采用保守禁行；真实右转及行人交互可能不同']
    (OUT/'manifest.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
    print('Built candidate timeline',len(timeline),'max green reconciliation',meta['green_reconciliation_max_abs_s'],flush=True)


def simulate():
    core.HERE=OUT;init.HERE=OUT
    init.simulate_aligned(signal_mode='absolute_timeline')
    planned=pd.read_csv(OUT/'input_states.csv');baseline=pd.read_csv(BASE/'input_states.csv')
    pd.testing.assert_frame_equal(planned,baseline)
    print('All 101 input plans identical to baseline',flush=True)


def render():
    core.HERE=OUT
    core.render(signal_label='RSM约束重建 · 时钟−28秒候选 · 未完全核验 · 101辆完整子集',
                output_name=ROOT/'outputs/videos/02_after_rsm_candidate_unverified.mp4')


if __name__=='__main__':
    command=sys.argv[1] if len(sys.argv)>1 else 'all'
    if command in ['all','build']:build()
    if command in ['all','simulate']:simulate()
    if command in ['all','render']:render()
