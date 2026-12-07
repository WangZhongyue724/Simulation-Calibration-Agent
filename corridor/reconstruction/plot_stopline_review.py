"""Plot model stop lines alongside the digitized historical markings."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np
from PIL import Image

from corridor.reconstruction.build_corridor import points
from corridor.reconstruction.stopline_review import CORRIDOR, load_rules


def plot(network,output):
    review=CORRIDOR/'review'
    raster=Image.open(review/'corridor_historical_orthophoto.png')
    extent=json.loads((review/'corridor_historical_aerial_manifest.json').read_text('utf-8'))['sumo_extent_m']
    root=ET.parse(network).getroot()
    refs=load_rules()
    limits={'J1':(-14,34,1,36),'J2':(-34,30,98,156),
            'J3':(-47,12,302,349),'J4':(-93,-27,435,487)}
    fig,axes=plt.subplots(2,2,figsize=(12,11),layout='constrained')
    for ax,(junction,(xmin,xmax,ymin,ymax)) in zip(axes.flat,limits.items()):
        ax.imshow(raster,extent=extent)
        for key,row in refs.items():
            if key[:2]!=junction:
                continue
            for lane in root.findall(f"./edge[@id='{row['edge']}']/lane"):
                shape=points(lane.get('shape'))
                ax.plot(*shape.T,color='#7ee9ff',lw=1.,alpha=.85)
                dx,dy=shape[-1]-shape[-2]
                tangent=np.array([-dy,dx])/np.hypot(dx,dy)
                bar=shape[-1]+np.array([[-1.35],[1.35]])*tangent
                ax.plot(*bar.T,color='#fd52af',lw=2.,alpha=.90)
            line=np.asarray(row['line'])
            confirmed=row['action']=='align'
            ax.plot(*line.T,color='#45f5a0' if confirmed else '#ffcf54',lw=1.5,ls='--')
            ax.annotate(key[-1],line.mean(axis=0),xytext=(5,6),textcoords='offset points',
                        color='white',fontsize=9,weight='bold',
                        bbox={'facecolor':'#223f4d','edgecolor':'none','pad':2})
        ax.set(xlim=(xmin,xmax),ylim=(ymin,ymax),xlabel='Local x (m)',ylabel='Local y (m)')
        ax.set_title(junction,loc='left',weight='bold',fontsize=13)
    fig.suptitle('J1–J4  |  Historical stop-line review',fontweight='bold',fontsize=16)
    handles=[Line2D([0],[0],color=c,ls=ls,lw=2,label=label)
             for c,ls,label in [('#45f5a0','--','Digitized white marking'),
                               ('#ffcf54','--','Candidate marking / crosswalk edge'),
                               ('#fd52af','-','SUMO stop line')]]
    axes[-1,0].legend(handles=handles,loc='lower left',fontsize=8)
    fig.savefig(output,dpi=180)
    plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--net',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    plot(args.net,args.output)
