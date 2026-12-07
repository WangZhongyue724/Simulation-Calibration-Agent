"""Plot the four road-network reconstruction checks and package their source results."""

import argparse
from collections import Counter
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np
import pandas as pd

if not __package__:
    sys.path.insert(0,str(Path(__file__).resolve().parents[3]))

from src.calibration.evaluation import extractors as ex
from src.calibration.evaluation import network_metrics as nm
from src.calibration.evaluation.visualizer import digest, read_summary

ROOT = Path(__file__).resolve().parents[3]
STAGE = '1_network_reconstruction'
SIDES = {'N':'北进口','S':'南进口','W':'西进口','E':'东进口'}
BAYS = {'north_left_added_lane':'北左转新增道','south_left':'南左转','north_right':'北右转'}
TURN_STYLES = {'l':('#b45539','左转'),'s':('#246499','直行'),'r':('#268371','右转'),
               't':('#8554a1','掉头')}
SOURCE_STYLES = {
    'registered_historical_aerial':('#268371','配准历史影像'),
    'observed_queue_head_p10':('#246499','实测队首 P10'),
    'model_geometry_proxy':('#8d99a8','模型代理线'),
    'unverified_missing_reference':('#d0d6de','缺少参考'),
}
INK, TEXT, GRID = '#20364c','#43576b','#e2e9f0'


def configure_fonts():
    fallback = []
    for path in (Path('C:/Windows/Fonts/msyh.ttc'),Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')):
        if path.is_file():
            font_manager.fontManager.addfont(str(path))
            fallback.append(font_manager.FontProperties(fname=str(path)).get_name())
    plt.rcParams.update({'font.family':[*fallback,'Microsoft YaHei','SimHei','DejaVu Sans'],
                         'axes.unicode_minus':False,'pdf.fonttype':42,'axes.labelcolor':INK,
                         'text.color':INK,'xtick.color':TEXT,'ytick.color':TEXT})


def style(ax, title, grid='y'):
    ax.set_title(title,loc='left',fontsize=14,fontweight='bold',pad=12)
    ax.set_axisbelow(True)
    ax.grid(axis=grid,color=GRID,linewidth=.75)
    for side in ('top','right'):
        ax.spines[side].set_visible(False)
    for side in ('left','bottom'):
        ax.spines[side].set_color('#b9c7d4')
    ax.tick_params(length=3,labelsize=10)


def unavailable(ax, message):
    ax.text(.5,.48,message,ha='center',va='center',color=TEXT,transform=ax.transAxes)
    ax.set_xticks([])
    ax.set_yticks([])


def panel_connections(ax, net):
    counts = Counter(link['tl'] for start,end,link in net.connections
                     if start and end and 'tl' in link)
    controller = counts.most_common(1)[0][0] if counts else None
    turns = []
    for start,end,link in net.connections:
        if not start or not end or net.lanes[start][0] in net.internal:
            continue
        if controller and link.get('tl') != controller:
            continue
        chain = net.chain(link.get('via'),end)
        shape = (np.concatenate([net.lanes[lane][1] for lane in chain]) if chain else
                 np.array([net.lanes[start][1][-1],net.lanes[end][1][0]]))
        turns.append((link.get('dir','').lower(),shape))
    style(ax,'车道转向连接','both')
    if not turns:
        unavailable(ax,'无车道连接几何')
        return
    for edge,points,_ in net.lanes.values():
        if edge not in net.internal:
            ax.plot(*points.T,color='#b6c3d0',lw=1.05,zorder=1)
    kinds = set()
    for direction,points in turns:
        kinds.add(direction)
        shade,_ = TURN_STYLES.get(direction,('#6c7481','其他'))
        ax.plot(*points.T,color=shade,lw=1.55,alpha=.91,zorder=3)
        distance = np.r_[0,np.linalg.norm(np.diff(points,axis=0),axis=1).cumsum()]
        if distance[-1] > 1:
            begin,end = distance[-1]*.68,distance[-1]*.81
            a,b = [tuple(np.interp(t,distance,axis) for axis in points.T) for t in (begin,end)]
            ax.annotate('',xy=b,xytext=a,arrowprops=dict(arrowstyle='-|>',color=shade,lw=1.05,
                        mutation_scale=8,shrinkA=0,shrinkB=0),zorder=4)
    cloud = np.concatenate([shape for _,shape in turns])
    center = (cloud.max(axis=0)+cloud.min(axis=0))/2
    xspan,yspan = np.maximum(np.ptp(cloud,axis=0)/2+13,[32,30])
    ax.set(xlim=(center[0]-xspan,center[0]+xspan),ylim=(center[1]-yspan,center[1]+yspan),
           xlabel='X（m）',ylabel='Y（m）',aspect='equal')
    styles = [TURN_STYLES[key] for key in TURN_STYLES if key in kinds]
    if kinds-TURN_STYLES.keys():
        styles.append(('#6c7481','其他'))
    styles.insert(0,('#b6c3d0','车道中心线'))
    ax.legend(handles=[Line2D([0],[0],color=color,lw=2,label=label) for color,label in styles],
              loc='upper right',fontsize=9,framealpha=.9,edgecolor='none')


def panel_lateral(ax, statistics, samples):
    style(ax,'轨迹到车道中心线的横向距离')
    by_app = statistics.get('by_approach',{})
    groups = [key for key in SIDES if key in by_app]
    groups.extend(sorted(set(by_app)-set(groups)))
    groups = [key for key in groups if by_app[key].get('n',0)]
    if not groups:
        unavailable(ax,'无同口径的横向残差分布或分进口统计')
        return
    xs = np.arange(len(groups))
    maes = [by_app[key]['mae_m'] for key in groups]
    p95 = [by_app[key]['p95_m'] for key in groups]
    if samples is None:
        ax.bar(xs-.17,maes,.32,color='#246499',label='MAE')
        ax.bar(xs+.17,p95,.32,color='#ad6938',label='P95')
    else:
        arrays = [samples.loc[samples.approach.eq(key),'residual_m'].to_numpy() for key in groups]
        ax.boxplot(arrays,positions=xs,widths=.38,showfliers=False,patch_artist=True,
                   boxprops=dict(facecolor='#deebf5',edgecolor='#527da4'),
                   medianprops=dict(color='#31577d',lw=1.5),
                   whiskerprops=dict(color='#527da4'),capprops=dict(color='#527da4'))
        ax.scatter(xs-.12,maes,marker='D',s=31,color='#246499',label='MAE',zorder=4)
        ax.scatter(xs+.12,p95,marker='^',s=43,color='#ad6938',label='P95',zorder=4)
    for x,mae,p in zip(xs,maes,p95):
        ax.annotate(f'{mae:.2f}',(x-.12,mae),xytext=(-4,5),textcoords='offset points',
                    ha='right',color='#246499',fontsize=9)
        ax.annotate(f'{p:.2f}',(x+.12,p),xytext=(4,5),textcoords='offset points',
                    color='#9c542c',fontsize=9)
    half = statistics.get('half_lane_width_m',1.75)
    ax.axhline(half,color='#a24d52',lw=1.25,ls='--',label=f'半车道宽 {half:g} m')
    ax.set_xticks(xs,[f'{SIDES.get(key,key)}\nn = {by_app[key]["n"]:,}' for key in groups])
    ax.set(xlim=(-.55,len(groups)-.45),ylim=(0,max(half,max(p95))*1.24),ylabel='绝对横向距离（m）')
    ax.legend(loc='upper left',ncols=3,frameon=False,fontsize=9)


def panel_stopline(ax, rows):
    style(ax,'停车线与评价断面的纵向偏移','x')
    if not rows:
        unavailable(ax,'无停车线偏移记录')
        return
    groups = [key for key in SIDES if key in rows]
    groups.extend(sorted(set(rows)-set(groups)))
    max_value = max([item[key] for item in rows.values() for key in ('offset_m','evaluation_section_offset_m')
                     if item.get(key) is not None],default=0)
    limit = max(.12,max_value*1.32)
    sources = set()
    for pos,side in enumerate(groups):
        row = rows[side]
        evidence = row.get('evidence_source','unverified_missing_reference')
        if evidence not in SOURCE_STYLES:
            evidence = 'unverified_missing_reference'
        sources.add(evidence)
        for delta,key,color in ((-.18,'offset_m',SOURCE_STYLES[evidence][0]),
                                (.18,'evaluation_section_offset_m','#246499')):
            value = row.get(key)
            if value is None:
                ax.text(limit*.015,pos+delta,'缺参考',va='center',color='#697a8c',fontsize=9)
                continue
            ax.barh(pos+delta,abs(value),height=.24,color=color)
            ax.annotate(f'{abs(value):.3f}',(abs(value),pos+delta),xytext=(5,0),
                        textcoords='offset points',va='center',fontsize=9)
    ax.set_yticks(range(len(groups)),[SIDES.get(key,key) for key in groups])
    ax.set(xlim=(0,limit),ylim=(len(groups)-.40,-.60),xlabel='最大绝对纵向偏移（m）')
    handles = [Patch(color=color,label=label) for tag,(color,label) in SOURCE_STYLES.items() if tag in sources]
    handles.append(Patch(color='#246499',label='评价断面'))
    ax.legend(handles=handles,frameon=False,fontsize=9,loc='upper right')


def panel_bays(ax, bays):
    style(ax,'转向专用道长度与参考差')
    if not bays:
        unavailable(ax,'无转向专用道长度记录')
        return
    names = list(bays)
    limit, showed_pair, showed_missing = 0, False, False
    for i,key in enumerate(names):
        bay = bays[key]
        simulated, reference = bay.get('sim_length_m'),bay.get('ref_length_m')
        limit = max(limit,simulated or 0,reference or 0)
        if simulated is None:
            ax.text(i,2,'缺路网长度',ha='center',color=TEXT)
        elif reference is None:
            ax.bar(i,simulated,.47,color='#e3e9f0',edgecolor='#66788b',hatch='///',linewidth=.8)
            ax.annotate(f'{simulated:.2f} m\n缺外部参考',(i,simulated),xytext=(0,6),textcoords='offset points',
                        ha='center',fontsize=9,color=TEXT)
            showed_missing = True
        else:
            ax.bar(i-.18,simulated,.34,color='#246499')
            ax.bar(i+.18,reference,.34,color='#268371')
            error = bay.get('error_m')
            note = f'ΔL {error:+.2f} m' if error is not None else '误差未核实'
            ax.annotate(note,(i,max(simulated,reference)),xytext=(0,6),
                        textcoords='offset points',ha='center',fontsize=9)
            showed_pair = True
    ax.set_xticks(range(len(names)),[BAYS.get(key,key) for key in names])
    ax.set(ylim=(0,max(15,limit*1.22)),ylabel='长度（m）')
    handles = []
    if showed_pair:
        handles.extend([Patch(color='#246499',label='仿真长度'),Patch(color='#268371',label='参考长度')])
    if showed_missing:
        handles.append(Patch(facecolor='#e3e9f0',edgecolor='#66788b',hatch='///',label='仿真长度（缺外部参考）'))
    if handles:
        ax.legend(handles=handles,frameon=False,fontsize=9,loc='upper right')


def verified_samples(net, config, config_meta, summary):
    ext = summary['stages'][STAGE].get('extended_metrics',{})
    expected = ext.get('lane_centerline_lateral_offset',{})
    if not expected.get('overall',{}).get('n') or not config:
        return None
    if ext['reference'].get('sha256') != config_meta.get('sha256'):
        raise ValueError('Reference SHA-256 differs from the evaluated reference')
    meta = summary['meta']
    observation = meta['observation']
    obs_dir,run = ROOT / observation['source'],Path(meta['run'])
    observations = obs_dir/'post_entry_observed_trajectories.csv'
    cohort = obs_dir/'complete_cohort.csv'
    route_file = run/'complete_cohort.rou.xml'
    if not all(path.is_file() for path in (observations,cohort,route_file)):
        return None
    for path in (observations,cohort):
        if digest(path)!=meta['observation_sha256'][path.name]:
            raise ValueError(f'Frozen observation changed: {path}')
    if digest(route_file)!=meta['input_sha256'][route_file.name]:
        raise ValueError(f'Evaluated routes changed: {route_file}')
    data = {'cohort':pd.read_csv(cohort),'routes':ex.routes(route_file)}
    people = nm.identities(data)
    obs = ex.read_observed(observations,observation['origin_unix_ms'])
    batches = []
    actual = nm.lane_centerline_lateral_offset(
        net,obs,nm.trajectory_routes(data,config,people),people,config,nm.paths_by_pair(net),
        sample_batches=batches,
    )
    if actual!=expected:
        raise ValueError('The point-level lateral distribution differs from the evaluated aggregates')
    return pd.concat(batches,ignore_index=True) if batches else None


def render(summary_path, net_path, ref_path, output):
    summary = read_summary(summary_path)
    stage = summary['stages'][STAGE]
    extension = stage.get('extended_metrics',{})
    meta = summary['meta']
    net_path = net_path or Path(meta['run'])/'diagnostic.net.xml'
    if digest(net_path)!=meta.get('input_sha256',{}).get('diagnostic.net.xml',digest(net_path)):
        raise ValueError('Network SHA-256 differs from the evaluated network')
    net = nm.Network(net_path)
    config,config_meta = nm.load_reference(ref_path)
    lateral = extension.get('lane_centerline_lateral_offset',{})
    samples = verified_samples(net,config,config_meta,summary)
    stops = extension.get('stopline_and_section_offset',{}).get('approaches',{})
    if not stops:
        stops = {side:dict(offset_m=value.get('max_offset_m'),evidence_source=value.get('evidence'))
                 for side,value in stage.get('stopline_offsets',{}).items()}
    bays = extension.get('turn_bay_length_error',{}).get('bays')
    if bays is None:
        bays = nm.turn_bay_length_error(net,config)['bays']

    panels = (
        ('01_lane_turn_connections',lambda ax:panel_connections(ax,net)),
        ('02_lateral_distance_distribution',lambda ax:panel_lateral(ax,lateral,samples)),
        ('03_stopline_and_section_offsets',lambda ax:panel_stopline(ax,stops)),
        ('04_turn_bay_lengths',lambda ax:panel_bays(ax,bays)),
    )
    configure_fonts()
    packaged = not output.suffix
    if packaged:
        output.mkdir(parents=True,exist_ok=False)
        main = output/'j2_network_reconstruction_4panel.png'
    else:
        main = output
        main.parent.mkdir(parents=True,exist_ok=True)
        if main.exists():
            raise FileExistsError(main)

    fig,axes = plt.subplots(2,2,figsize=(15,10),layout='constrained')
    fig.suptitle(f'J2 路网重建评价  ·  种子 {meta.get("seed","—")}',fontsize=20,fontweight='bold')
    for label,ax,(_,draw) in zip('abcd',axes.flat,panels):
        draw(ax)
        ax.set_title(f'（{label}）'+ax.get_title(loc='left'),loc='left',fontsize=14,fontweight='bold',pad=12)
    fig.savefig(main,dpi=250,facecolor='white')
    plt.close(fig)

    if packaged:
        files = [main]
        for name,draw in panels:
            fig,ax = plt.subplots(figsize=(8,5),layout='constrained')
            draw(ax)
            path = output/f'{name}.png'
            fig.savefig(path,dpi=250,facecolor='white')
            plt.close(fig)
            files.append(path)
        results = output/'network_reconstruction_metrics.json'
        results.write_text(json.dumps({'meta':{'seed':meta.get('seed'),'protocol_sha256':meta.get('protocol_sha256')},
                                       'stage':STAGE,'metrics':stage},ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
        files.append(results)
        if samples is not None:
            path = output/'lateral_offset_samples.csv'
            samples.to_csv(path,index=False,encoding='utf-8-sig',float_format='%.9f')
            files.append(path)
        manifest = {
            'seed':meta.get('seed'),'figure_source':{'summary':str(summary_path.resolve()),
                                                   'sha256':digest(summary_path)},
            'network_sha256':digest(net_path),'reference':config_meta,
            'lateral_samples':len(samples) if samples is not None else None,
            'files':[{'path':path.name,'sha256':digest(path)} for path in files],
        }
        (output/'visual_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    return main


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--summary',type=Path,required=True)
    parser.add_argument('--net',type=Path)
    parser.add_argument('--ref',type=Path,default=nm.DEFAULT_REFERENCE)
    parser.add_argument('--output',type=Path,required=True,help='New results directory or image filename')
    args = parser.parse_args()
    print(render(args.summary,args.net,args.ref,args.output))


if __name__=='__main__':
    main()
