"""Render only the evaluator's frozen JSON and declared CSV artifacts."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

if not __package__:
    sys.path.insert(0,str(Path(__file__).resolve().parents[3]))


def digest(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream,'sha256').hexdigest()


def read_summary(path):
    return json.loads(Path(path).read_text('utf-8'))


def artifact(path,summary,key):
    root = Path(path).resolve().parent
    item = summary['meta']['artifacts'][key]
    source = (root/item['path']).resolve()
    if not source.is_relative_to(root) or digest(source)!=item['sha256']:
        raise ValueError(f'Invalid or changed CSV artifact: {key}')
    with source.open(encoding='utf-8',newline='') as stream:
        return list(csv.DictReader(stream))


def prepare(output,summaries):
    out = Path(output).resolve()
    if out.exists() or any(out.is_relative_to(Path(p).resolve().parent) for p in summaries):
        raise ValueError('Visualization output must be a new directory outside the evaluation package')
    out.mkdir(parents=True,exist_ok=False)
    return out


def manifest(out,action,summaries,files,events=None):
    result = dict(action=action,protocol_sha256=read_summary(summaries[0])['meta']['protocol_sha256'],
                  summaries=[dict(path=str(Path(p).resolve()),sha256=digest(p)) for p in summaries],
                  files=[dict(path=f.name,sha256=digest(f)) for f in files],events=events or [])
    (out/'visual_manifest.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf-8')
    return result


def pyplot():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    return plt


def number(row,name):
    return float(row[name]) if row.get(name) not in ('',None) else math.nan


def metrics(summary_path,output):
    summary = read_summary(summary_path)
    tables = {key:artifact(summary_path,summary,key) for key in
              ('queue_timeseries','discharge_timeseries','vehicle_pairs','cycle_metrics')}
    out = prepare(output,[summary_path])
    plt = pyplot()
    files = []
    for key,label in [('queue_timeseries','Stopped queue (vehicles)'),
                      ('discharge_timeseries','Cumulative discharge (vehicles)')]:
        fig,axes = plt.subplots(1,2,figsize=(11,3.4),layout='constrained')
        rows = tables[key]
        for ax,lane in zip(axes,sorted({row['lane'] for row in rows})):
            facet = [r for r in rows if r['lane']==lane]
            for side,color in [('observed','#195d92'),('simulated','#bb4f2c')]:
                ax.step([number(r,'time_s') for r in facet],[number(r,side) for r in facet],
                        where='post',label=side,color=color)
            ax.set(title=f'Lane {lane}',xlabel='Simulation clock (s)',ylabel=label)
            ax.grid(alpha=.2)
        axes[0].legend(frameon=False)
        files.append(out/f'{key}.png')
        fig.savefig(files[-1],dpi=145)
        plt.close(fig)
    cycles = tables['cycle_metrics']
    groups = sorted({(r['movement'],r['lane']) for r in cycles})
    fig,axes = plt.subplots(max(1,math.ceil(len(groups)/4)),4,figsize=(13,8),layout='constrained',squeeze=False)
    for ax,group in zip(axes.flat,groups):
        rows = [r for r in cycles if (r['movement'],r['lane'])==group]
        for label,offset,color in [('obs',-.18,'#195d92'),('sim',.18,'#bb4f2c')]:
            ax.bar([number(r,'cycle')+offset for r in rows],[number(r,f'count_{label}') for r in rows],
                   width=.36,color=color,label=label)
        ax.set(title=f'{group[0]} | {group[1]}',xlabel='Cycle',ylabel='Vehicles')
        ax.grid(axis='y',alpha=.18)
    for ax in list(axes.flat)[len(groups):]:
        ax.set_visible(False)
    if groups:
        axes.flat[0].legend(frameon=False)
    files.append(out/'cycle_discharge.png')
    fig.savefig(files[-1],dpi=145)
    plt.close(fig)
    pairs = tables['vehicle_pairs']
    fig,axes = plt.subplots(1,2,figsize=(11,4),layout='constrained')
    for ax,key in zip(axes,('exit_error_s','travel_error_s')):
        for group in sorted({r['group'] for r in pairs}):
            rows = [r for r in pairs if r['group']==group]
            ax.scatter([number(r,'obs_exit_s') for r in rows],[number(r,key) for r in rows],
                       s=12,alpha=.65,label=group)
        ax.axhline(0,color='#526572',lw=1)
        ax.set(xlabel='Observed exit (s)',ylabel=key.replace('_',' '))
        ax.grid(alpha=.18)
    axes[0].legend(frameon=False,fontsize=7,ncol=2)
    files.append(out/'vehicle_errors.png')
    fig.savefig(files[-1],dpi=145)
    plt.close(fig)
    return manifest(out,'metrics',[summary_path],files)


def keyframes(summary_path,output,include_context=False):
    from PIL import Image, ImageDraw, ImageFont
    from src.simulation.make_comparison import paint_vehicle

    summary = read_summary(summary_path)
    rows = artifact(summary_path,summary,'keyframe_samples')
    roads = artifact(summary_path,summary,'map_segments')
    out = prepare(output,[summary_path])
    files = []
    font_path = Path('C:/Windows/Fonts/arial.ttf')
    font = ImageFont.truetype(str(font_path),15) if font_path.is_file() else ImageFont.load_default()
    width,height = 330,310
    events = summary['anomaly_events'] + (summary.get('context_events',[]) if include_context else [])
    for event in events:
        x0,x1,y0,y1 = event['roi']
        scale = min((width-20)/(x1-x0),(height-34)/(y1-y0))
        offsets = event['frame_offsets_s']
        image = Image.new('RGB',(width*2,height*len(offsets)+35),'#eef2f4')
        ImageDraw.Draw(image).text((10,9),f"{event['type']} | t={event['t_s']:.1f}s | {', '.join(event['vehicles'])}",
                                   fill='#1d2e42',font=font)
        for row,offset in enumerate(offsets):
            for column,source in enumerate(('observed','simulated')):
                panel = Image.new('RGB',(width,height),'#e7eef0')
                draw = ImageDraw.Draw(panel)
                def xy(x,y):
                    return (width/2+(x-(x0+x1)/2)*scale, (height+20)/2-(y-(y0+y1)/2)*scale)
                paint = [r for r in rows if r['event_id']==event['id'] and float(r['frame_offset_s'])==offset
                         and r['source']==source]
                draw.rectangle((0,22,width-1,height-1),outline='#a7b6bf')
                for road in roads:
                    draw.line([xy(number(road,'x1'),number(road,'y1')),xy(number(road,'x2'),number(road,'y2'))],
                              fill='#a4b8be',width=1)
                for bar in summary['meta']['stoplines'].values():
                    draw.line([xy(*p) for p in bar],fill='#7951a5',width=2)
                for sample in paint:
                    x,y,a,l,w,s = (number(sample,key) for key in ('x','y','angle_rad','length_m','width_m','speed'))
                    paint_vehicle(draw,xy,scale,x,y,a,l,w,s)
                    if sample['trajectory'] in event['vehicles']:
                        cx,cy = xy(x,y)
                        draw.ellipse((cx-4,cy-4,cx+4,cy+4),outline='#312053',width=2)
                        draw.text((cx+5,cy-9),sample['trajectory'],fill='#312053',font=font,stroke_width=1,
                                  stroke_fill='white')
                draw.rectangle((0,0,width,22),fill='#f8fafb')
                draw.text((8,3),f"{source} | t={event['t_s']+offset:.1f}s",fill='#1d2e42',font=font)
                image.paste(panel,(column*width,35+row*height))
        path = out/f"{event['id']}.png"
        image.save(path)
        files.append(path)
    return manifest(out,'keyframes',[summary_path],files,events)


def compare(baseline,candidate,output):
    a,b = read_summary(baseline),read_summary(candidate)
    if a['meta']['protocol_sha256']!=b['meta']['protocol_sha256']:
        raise ValueError('Cannot compare different protocol_sha256 values')
    if a['meta']['seed']!=b['meta']['seed'] or a['meta']['observation_sha256']!=b['meta']['observation_sha256']:
        raise ValueError('Visual comparison requires the same seed and observation')
    out = prepare(output,[baseline,candidate])
    plt = pyplot()
    titles = ('Network: sustained GAR gap (s)','Demand: maximum insertion delay (s)',
              'Signals: protected conflict ticks','Safety: trajectory coverage',
              'Behavior: exit timing MAE (s)','Independent validation')
    fields = ('longest_gar_gap_excess_s','insertion_delay_max_s','protected_conflict_ticks',
              'trajectory_sample_coverage','exit_mae_s','independent_observation_error')
    fig,axes = plt.subplots(2,3,figsize=(12,6.8),layout='constrained')
    for ax,title,key,stage in zip(axes.flat,titles,fields,a['stages']):
        y = [run['stages'][stage][key] for run in (a,b)]
        if all(value is None for value in y):
            ax.text(.5,.5,'Pending independent evidence',transform=ax.transAxes,ha='center')
        else:
            ax.bar(['Baseline','Candidate'],[value if value is not None else math.nan for value in y],
                   color=['#195d92','#bb4f2c'],width=.5)
            ax.grid(axis='y',alpha=.2)
        ax.set_title(title,fontsize=10)
    fig.suptitle(f"J2 matched seed {a['meta']['seed']} | Score: {a['verdict']['total_score']} → {b['verdict']['total_score']}")
    path = out/'stage_comparison.png'
    fig.savefig(path,dpi=145)
    plt.close(fig)
    return manifest(out,'compare',[baseline,candidate],[path])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command',required=True)
    for command in ('metrics','keyframes','compare'):
        item = sub.add_parser(command)
        if command=='compare':
            item.add_argument('--baseline',required=True)
            item.add_argument('--candidate',required=True)
        else:
            item.add_argument('--summary',required=True)
        if command=='keyframes':
            item.add_argument('--include-context',action='store_true')
        item.add_argument('--output',required=True)
    args = parser.parse_args()
    if args.command=='compare':
        compare(args.baseline,args.candidate,args.output)
    elif args.command=='keyframes':
        keyframes(args.summary,args.output,args.include_context)
    else:
        metrics(args.summary,args.output)


if __name__=='__main__':
    main()
