"""Select verified historical evidence; refuse to label unknown phase times real."""
from pathlib import Path
import csv,hashlib,json,sys,xml.etree.ElementTree as E
import pandas as pd
from audit_signal import P,ROOT,records,cycle,output

def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()

def main():
    rs=records();source=ROOT/'data/external/signal_archive';verified={}
    for name in ['int088.JPG','int088.pdf','RSM088-061605.txt','Lankershim_Blvd_Metadata_Documentation.pdf']:
        f=(ROOT/'data/external/references' if name.endswith('Documentation.pdf') else source)/name
        verified[name]={'file':str(f.relative_to(ROOT)),'sha256':sha(f)}
        again=P/'downloads/additional_official'/name
        if again.exists():
            assert sha(again)==sha(f)
            verified[name]['independently_redownloaded_identical']=True
    facts=[]
    descriptions={1:'北进口南向左转',2:'南进口北向直行',3:'东进口西向直行/左转',
                  4:'西进口东向车辆',5:'南进口北向左转',6:'北进口南向直行',8:'北侧行人过街'}
    for phase in [1,2,3,4,5,6,8]:
        yellow={1:3,2:3.9,3:3.5,4:3.5,5:3,6:3.9,8:3.5}[phase]
        red={1:1,2:1.5,3:2.4,4:2.4,5:1,6:1.5,8:2.4}[phase]
        facts.append({'historical_phase':phase,'movement':descriptions[phase],
            'yellow_s':yellow,'all_red_s':red,'evidence':'int088.pdf pages 1-2',
            'green_begin_at_t0_s':'UNKNOWN','green_end_at_t0_s':'UNKNOWN'})
    output('historical_phase_facts.csv',facts)
    net=E.parse(ROOT/'configs/network/j2.net.xml').getroot();mapping=[]
    for c in net.findall('connection'):
        if c.get('tl')!='J2':continue
        side=c.get('from');dest=c.get('to');di=c.get('dir');status='历史控制对象已确认；精确切换时刻未确认'
        if side=='S_in':phase='2' if di=='s' else '5' if di=='l' else 'OLB(parent=3)'
        elif side=='N_in':phase='6' if di=='s' else '1' if di=='l' else '6?'
        elif side=='E_in':phase='OLA(parent=1)' if di=='r' else '3'
        elif side=='W_in':phase='4' if di!='r' else '4?'
        else:raise RuntimeError(side)
        if di=='r':status='右转对象/overlap参照历史表；具体车道、红灯右转和优先关系仍待确认'
        mapping.append({'SUMO_linkIndex':int(c.get('linkIndex')),'from_lane':side+'_'+c.get('fromLane'),
            'to_lane':dest+'_'+c.get('toLane'),'direction':di,'historical_phase_or_overlap':phase,
            'evidence_status':status})
    mapping.sort(key=lambda z:z['SUMO_linkIndex']);assert [x['SUMO_linkIndex'] for x in mapping]==list(range(20))
    output('current_network_phase_mapping.csv',mapping)
    closure=[]
    for r in rs:
        _,err=cycle(r,'green');closure.append({'RSM_TIME':r['time'],'CYC_s':r['cycle'],
            'OFS_recorded':r['offset'],'NS_plus_EW_under_green_interpretation_s':r['cycle']+err,
            'closure_error_s':round(err,6),'modified_recorded_values':False,
            'interpretation_status':'解释诊断，不是控制器格式已确证'})
    output('cycle_closure_audit.csv',closure)
    old=pd.read_csv(P/'reference_hypotheses.csv');best=old.iloc[0].to_dict()
    # Confirm precisely what official archive provided, not an assumed event log.
    members=json.loads((P/'official_signal_archive_members.json').read_text('utf-8'))
    files88=[x for x in members['members'] if '088' in x]
    summary={'objective':'恢复2005-06-16录像时段实际执行信号；不进行延误优化或绿信比重设计',
        'selected_source':'RSM088-061605.txt real-time records + int088.pdf controller settings',
        'controller_id':'088','date':'2005-06-16','data_for_weekday':'Thursday',
        'source_verification':verified,'official_archive_crc':'passed',
        'official_088_members':files88,
        'raw_cycle_seconds':sorted({r['cycle'] for r in rs}),
        'raw_offset_values':sorted({r['offset'] for r in rs}),
        'raw_records_unchanged':True,
        'phase_mapping_connections':20,'green_onsets_at_simulation_zero':'UNKNOWN',
        'time_origin':'simulation 0 = trajectory epoch 1118935800000, nominal PDT 08:30:00',
        'clock_evidence':'Metadata page14 maps dataset start to RSM08:27:34; nominal trajectory08:28 start implies about+26s. First available frame3 is08:28:00.2; dataset-start/frame semantics not precise enough to claim a proven 0.1s anchor.',
        'reference_search':{'hypotheses_tested':len(old),'best_but_rejected':best,
            'method':'Fixed recorded phase values; compare green/split interpretations, neighbouring-row association, constant time-reference offsets. No delay/green-ratio optimization.',
            'limitation':'Same observations used to rank hypotheses; candidate gates not confirmed stoplines, east/west coverage incomplete. Does not prove all possible controller logics impossible.'},
        'missing_evidence':['TIME reference and previous/current-cycle semantics for the historical ATSAC report',
            'High-resolution phase-change timestamps, or timestamped video with directly readable signal states',
            'Confirmed right-turn lane/overlap and red-turn control details'],
        'pedestrian_calls':'Not supplied in RSM according to official metadata; p8 is not a pedestrian call event log',
        'safe_to_replace_real_signal':False,
        'deployment_status':'真实数据源已选定；真实绝对灯色时间轴未通过核验；未替换视频假设信号',
        'preserved_video':{'file':'outputs/videos/01_before_90s_assumed_signal.mp4',
            'sha256':sha(ROOT/'outputs/videos/01_before_90s_assumed_signal.mp4')},
        'preserved_network':{'file':'configs/network/j2.net.xml','sha256':sha(ROOT/'configs/network/j2.net.xml')}}
    (P/'real_signal_selection.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    print('Verified real sources, 20 link mappings;',len(old),'reference hypotheses; best rejected',best)

if __name__=='__main__':main()
