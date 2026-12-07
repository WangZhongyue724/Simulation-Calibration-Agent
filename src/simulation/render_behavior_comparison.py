"""Render observed, default and calibrated trajectories on a common evaluation clock."""
import argparse
from datetime import datetime, timedelta
import json
import math
from pathlib import Path
import subprocess

import imageio_ffmpeg
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont

from src.calibration.evaluation import extractors
from src.calibration.evaluation.evaluate import sha
from src.simulation.make_comparison import ROOT, paint_vehicle


def video(before_summary,after_summary,output):
    before,after = (json.loads(p.read_text('utf-8')) for p in (before_summary,after_summary))
    if before['meta']['seed']!=after['meta']['seed'] or before['meta']['protocol_sha256']!=after['meta']['protocol_sha256']:
        raise ValueError('Video inputs must share the seed and frozen protocol')
    meta = before['meta']
    old,new = (Path(s['meta']['run']) for s in (before,after))
    obs = ROOT/meta['observation']['source']/'post_entry_observed_trajectories.csv'
    simulation = [p/'simulation.fcd.xml' for p in (old,new)]
    for source,s in zip(simulation,(before,after)):
        if sha(source)!=s['meta']['input_sha256']['simulation.fcd.xml']:
            raise ValueError('A simulation trajectory file changed after evaluation')
    if sha(obs)!=meta['observation_sha256'][obs.name] or before['meta']['observation_sha256']!=after['meta']['observation_sha256']:
        raise ValueError('Observation inputs differ')
    cohort = pd.read_csv(old/'complete_cohort.csv')
    sizes = cohort.set_index('trajectory')[['length_m','width_m']].to_dict('index')
    origin = meta['observation']['origin_unix_ms']
    frames = [extractors.read_observed(obs,origin),*(extractors.read_simulation(p,.1,None,include_heading=True)
                                                     for p in simulation)]
    bounds = (-62.,51.,62.,299.)
    x0,y0,x1,y1 = bounds
    w,h = 654,1306
    header = 85
    width,height = 3*w+2*10,h+header+31
    sx,sy = w/(x1-x0),h/(y1-y0)
    # Calibrate both panel scales with a single meter-to-pixel factor.
    scale = min(sx,sy)
    map_w,map_h = round((x1-x0)*scale),round((y1-y0)*scale)
    starts = [k*(w+10)+(w-map_w)//2 for k in range(3)]
    top = header+(h-map_h)//2
    image = ROOT/'data/external/historical_geometry/J2_orthorectified.png'
    with Image.open(image) as background:
        sw,sh = background.size
        rect = ((x0+100)*sw/200,(300-y1)*sh/300,(x1+100)*sw/200,(300-y0)*sh/300)
        panel = background.crop(rect).convert('RGB').resize((map_w,map_h),Image.Resampling.BICUBIC)
    base = Image.new('RGB',(width,height),'#dce5ec')
    draw = ImageDraw.Draw(base)
    possible = (Path('C:/Windows/Fonts/msyh.ttc'),Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'))
    font_path = next((p for p in possible if p.is_file()),None)
    def font(size):
        return ImageFont.truetype(str(font_path),size) if font_path else ImageFont.load_default()
    for i,title in enumerate(('实测轨迹','标定前 · 默认行为','标定后 · 跟驰与换道')):
        left = i*(w+10)
        base.paste(panel,(starts[i],top))
        draw.text((left+20,13),title,font=font(23),fill='#172b40')
        if i:
            score = (before,after)[i-1]['verdict']['total_score']
            draw.text((left+20,44),f'冻结总分 {score:.4f}',font=font(16),fill='#34495b')
    draw.text((14,h+header+3),'速度颜色  红 < 0.5 m/s    黄 < 5 m/s    蓝绿 ≥ 5 m/s',font=font(16),fill='#263c4b')
    fclock = font(18)
    visible = []
    last = 0.
    for source in frames:
        last=max(last,float(source.t.max()))
        data = source.loc[source.t.ge(0)&source.x.between(x0,x1)&source.y.between(y0,y1)]
        groups = {int(k):list(rows[['trajectory','x','y','speed','heading']].itertuples(index=False,name=None))
                  for k,rows in data.groupby(np.rint(data.t*10).astype(int))}
        visible.append(groups)
    # Use the frozen development horizon and omit the blank tail after all recorded traffic.
    fps,speedup = 10,4
    times = np.arange(0,min(meta['observation']['time_window_s'][1],math.ceil(last))+1e-7,speedup/fps)
    output.parent.mkdir(parents=True,exist_ok=True)
    temp = output.with_suffix('.pending.mp4')
    cmd = [imageio_ffmpeg.get_ffmpeg_exe(),'-y','-f','rawvideo','-pixel_format','rgb24',
           '-video_size',f'{width}x{height}','-framerate',str(fps),'-i','-','-an','-c:v','libx264',
           '-preset','fast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(temp)]
    with output.with_suffix('.encoder.log').open('w',encoding='utf-8') as log:
        proc = subprocess.Popen(cmd,stdin=subprocess.PIPE,stderr=log)
        try:
            t0 = datetime(2005,6,16,8,30)
            for t in times:
                frame = base.copy()
                ink = ImageDraw.Draw(frame)
                tick = round(t*10)
                for j,left in enumerate(starts):
                    def xy(x,y):
                        return left+(x-x0)*scale,top+(y1-y)*scale
                    for ident,x,y,speed,heading in visible[j].get(tick,()):
                        dims=sizes[ident]
                        paint_vehicle(ink,xy,scale,x,y,heading,dims['length_m'],dims['width_m'],speed)
                clock = (t0+timedelta(seconds=float(t))).strftime('%H:%M:%S')
                ink.text((width-325,45),f'{clock}  |  t={t:05.1f} s  |  4×',font=fclock,fill='#263c4b')
                proc.stdin.write(frame.tobytes())
        finally:
            proc.stdin.close()
        if proc.wait():
            raise RuntimeError('FFmpeg encoding failed; see encoder log')
    temp.replace(output)
    output.with_suffix('.json').write_text(json.dumps(dict(seed=meta['seed'],width=width,height=height,
        fps=fps,speedup=speedup,frames=len(times),video_seconds=len(times)/fps,sha256=sha(output),
        inputs=[dict(path=str(p),sha256=sha(p)) for p in (obs,*simulation,image)]),
        ensure_ascii=False,indent=2)+'\n',encoding='utf-8')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('before','after','output'):
        parser.add_argument('--'+arg,type=Path,required=True)
    args = parser.parse_args()
    video(args.before,args.after,args.output)
