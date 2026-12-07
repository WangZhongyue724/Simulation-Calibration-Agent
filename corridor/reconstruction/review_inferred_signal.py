"""Generate signal inference figures and validate the exported SUMO programs."""

from pathlib import Path
import json
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np
import pandas as pd

from corridor.reconstruction.build_corridor import TOOLS, save
from corridor.reconstruction.infer_signal import BASE, END_GUARD_S, road_links


def movement_review(folder):
    data=pd.read_csv(folder/'crossing_signal_audit.csv')
    data['red_suspect']=data.candidate_color.eq('red')
    return data.groupby(['window','junction','movement','right_turn'],as_index=False).agg(
        crossings=('candidate_color','size'),red_suspects=('red_suspect','sum'),
        visible_exits=('exit_verified','sum'),queue_release_samples=('lead_error_s','count'),
        queue_release_mae_s=('lead_error_s',lambda x:x.abs().mean()))


def phase_plot(folder):
    intervals=pd.read_csv(folder/'inferred_phase_timeline.csv')
    obs=pd.read_csv(folder/'crossing_signal_audit.csv')
    begin,end=8*3600+45*60,8*3600+50*60
    fig,axes=plt.subplots(4,1,figsize=(13,9),sharex=True,layout='constrained')
    phases=[1,2,3,4,5,6]
    descriptions={1:'P1',2:'P2',3:'P3',4:'P4',5:'P5',6:'P6'}
    colors={1:'#386b8e',2:'#0e766e',3:'#936236',4:'#876d51',5:'#5893b2',6:'#24a38d'}
    for ax,j in zip(axes,['J1','J2','J3','J4']):
        subset=intervals.loc[intervals.junction.eq(j)&intervals.end_local_s.gt(begin)&intervals.start_local_s.lt(end)]
        for phase in phases:
            current=subset[subset.phase.eq(phase)]
            for row in current.itertuples():
                left,right=max(begin,row.start_local_s),min(end,row.end_local_s)
                ax.broken_barh([(left-begin,right-left)],(phase-.33,.66),facecolors=colors[phase])
        red=obs.loc[obs.junction.eq(j)&~obs.right_turn&obs.candidate_color.eq('red')&
                    obs.local_s.between(begin,end)]
        ax.scatter(red.local_s-begin,np.full(len(red),.22),s=10,color='#bf2841',marker='|')
        ax.set(ylim=(-.05,6.5),yticks=[.22,*phases],
               yticklabels=['Red?',*[descriptions[p] for p in phases]],xlim=(0,end-begin))
        ax.set_title(j,loc='left',fontweight='bold')
        ax.grid(axis='x',alpha=.22)
    axes[-1].set_xlabel('Seconds after 08:45 PDT  |  second recording, first five minutes')
    axes[0].legend(handles=[Line2D([0],[0],ls='-',lw=5,color='#0e766e',label='Inferred green window'),
                            Line2D([0],[0],ls='',marker='|',color='#bf2841',label='Non-right red candidate')],
                   loc='upper right',ncol=2,fontsize=9)
    fig.suptitle('Lankershim Boulevard  |  RSM-constrained phase replay',weight='bold',fontsize=16)
    fig.savefig(folder/'phase_timeline.png',dpi=180)
    plt.close(fig)


def validate(folder,network):
    sys.path.insert(0,str(TOOLS.parent/'tools'))
    import traci

    junctions,_=road_links(network)
    results={}
    for period,total in [(1,1020),(2,900)]:
        add=folder/f'period{period}.add.xml'
        root=ET.parse(add).getroot()
        report={}
        for tls in root.findall('tlLogic'):
            j=tls.get('id')
            links,foes=junctions[j]
            green_conflict=yellow_conflict=0.
            length=0.
            phase_count=0
            for phase in tls.findall('phase'):
                duration=float(phase.get('duration'))
                state=np.array(list(phase.get('state')))
                if len(state)!=len(links) or duration<=0:
                    raise ValueError(f'Malformed SUMO phase at {j}, recording {period}')
                protected=np.flatnonzero(state=='G')
                moving=np.flatnonzero(np.isin(state,['G','g']))
                yellow=np.flatnonzero(state=='y')
                if np.triu(foes[np.ix_(protected,protected)],1).any():
                    green_conflict+=duration
                if foes[np.ix_(moving,yellow)].any():
                    yellow_conflict+=duration
                length+=duration
                phase_count+=1
            if abs(length-total-END_GUARD_S)>1e-7 or green_conflict or yellow_conflict:
                raise ValueError(f'Invalid phase duration or conflicting signal at {j}, recording {period}')
            report[j]={'observed_replay_s':total,'post_recording_guard_s':END_GUARD_S,
                       'exported_program_s':round(length,2),'phases':phase_count,
                       'protected_conflict_s':green_conflict,'green_yellow_conflict_s':yellow_conflict}
        config=ET.Element('configuration')
        inputs=ET.SubElement(config,'input')
        ET.SubElement(inputs,'net-file',value=Path(os.path.relpath(network,folder)).as_posix())
        ET.SubElement(inputs,'additional-files',value=add.name)
        time=ET.SubElement(config,'time')
        ET.SubElement(time,'end',value=str(total))
        ET.SubElement(time,'step-length',value='0.1')
        path=folder/f'period{period}.sumocfg'
        save(config,path)
        process=subprocess.run([str(TOOLS/'sumo.exe'),'-c',path.name,
                                '--no-step-log','true','--verbose','true'],
                               cwd=folder,capture_output=True,text=True,
                               env={**os.environ,'SUMO_HOME':str(TOOLS.parent)})
        (folder/f'period{period}_load_check.log').write_text(process.stdout+process.stderr,encoding='utf-8')
        process.check_returncode()
        traci.start([str(TOOLS/'sumo.exe'),'-c',str(path.resolve()),'--no-step-log','true',
                     '--xml-validation','never'])
        try:
            active={j:traci.trafficlight.getProgram(j) for j in report}
        finally:
            traci.close()
        if any(v!=f'inferred_period_{period}' for v in active.values()):
            raise ValueError(f'Unexpected active SUMO program for recording {period}')
        results[str(period)]={'sumo_load_exit_code':process.returncode,'junctions':report,
                              'active_programs':active}
    (folder/'export_verification.json').write_text(json.dumps(results,indent=2),encoding='utf-8')


if __name__=='__main__':
    folder=BASE/'review/signal_inference'
    movement_review(folder).to_csv(folder/'crossing_audit_by_movement.csv',index=False)
    intervals=pd.read_csv(folder/'inferred_phase_timeline.csv')
    def clock(t):
        return f'{int(t//3600):02d}:{int(t%3600//60):02d}:{t%60:04.1f}'
    for key in ('cycle_end','start','end'):
        intervals[key+'_pdt']=intervals[key+'_local_s'].map(clock)
    intervals.to_csv(folder/'inferred_phase_timeline.csv',index=False)
    intervals.loc[intervals.cycle_end_local_s.between(8*3600+28*60,9*3600)].groupby(
        ['junction','phase'],as_index=False).candidate_green_s.agg(
        activations='size',green_median_s='median',green_min_s='min',green_max_s='max'
    ).to_csv(folder/'phase_green_summary.csv',index=False)
    validate(folder,BASE/'network/corridor.net.xml')
    phase_plot(folder)
