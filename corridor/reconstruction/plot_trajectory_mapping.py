"""Draw the before/after J1 trajectory check on the registered historical photo."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
import pandas as pd
from PIL import Image

from corridor.reconstruction.build_corridor import ROOT, points, raw_tracks


def draw(before_net,after_net,before,after):
    review=ROOT/'corridor/review'
    raster=Image.open(review/'corridor_historical_orthophoto.png')
    extent=json.loads((review/'corridor_historical_aerial_manifest.json').read_text('utf-8'))['sumo_extent_m']
    data=raw_tracks()
    second=data.recording.max()
    handles=[Line2D([0],[0],color='#098ca8',label='SUMO lane'),
             Line2D([0],[0],marker='o',ls='',color='#b58b1a',label='Observed front, sampled'),
             Line2D([0],[0],marker='o',ls='',color='#f24949',label='Northbound offset > 1.75 m, sampled')]
    variants=[(ET.parse(net),pd.read_csv(folder/'mapping_flags.csv.gz'),
               pd.read_csv(folder/'mapping_by_region.csv'))
              for net,folder in [(before_net,before),(after_net,after)]]
    tasks=[
        ('j1','J1 ramp and northbound trajectory mapping',(-5,35,3,36),
         ('J1_',':J1_','C12_NB','C21_SB'),1,0),
        ('j3_bay','J3 south approach and lane split',(-28,8,267,313),
         ('N_top','C23_SB','N_left_entry',':N_LEFT_ENTRY_',':C23_SB_SPLIT_',
          'C23_NB','N_out','J3_S_in',':N_',':C23_BAY_'),0,3),
    ]
    for key,heading,(xmin,xmax,ymin,ymax),edges,junction,section in tasks:
        xy=data.loc[data.recording.eq(second)&data.x.between(xmin,xmax)&data.y.between(ymin,ymax)].iloc[::21]
        fig,axes=plt.subplots(1,2,figsize=(11,5.3),layout='constrained')
        for ax,(root,flags,regions),title in zip(axes,variants,['Before','After']):
            ax.imshow(raster,extent=extent)
            lines=[points(lane.get('shape')) for edge in root.findall('edge')
                   if edge.get('id').startswith(edges) for lane in edge.findall('lane')]
            ax.add_collection(LineCollection(lines,colors='#40e1ff',linewidths=.8))
            ax.scatter(xy.x,xy.y,s=5,c='#f6dc83',alpha=.52,linewidths=0)
            issues=flags.loc[flags.recording.eq(second)&flags.int_id.eq(junction)&flags.section_id.eq(section)&
                             flags.direction.eq(2)&flags.distance_m.gt(1.75)].iloc[::15]
            ax.scatter(issues.x,issues.y,s=8,c='#ff5152',alpha=.8,linewidths=0)
            value=regions.loc[regions.recording.eq(second)&regions.int_id.eq(junction)&
                              regions.section_id.eq(section)&regions.direction.eq(2),'p95_m'].iloc[0]
            ax.set(xlim=(xmin,xmax),ylim=(ymin,ymax),xlabel='Local X (m)',ylabel='Local Y (m)')
            ax.set_title(f'{title}  |  Northbound region P95 {value:.2f} m',loc='left',fontweight='bold')
        fig.suptitle(heading,fontweight='bold',fontsize=15)
        axes[1].legend(handles=handles,loc='lower left',fontsize=8)
        fig.savefig(after/f'{key}_mapping_before_after.png',dpi=210)
        plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ['before-net','after-net','before','after']:
        parser.add_argument('--'+name,required=True,type=Path)
    args=parser.parse_args()
    draw(args.before_net,args.after_net,args.before,args.after)
