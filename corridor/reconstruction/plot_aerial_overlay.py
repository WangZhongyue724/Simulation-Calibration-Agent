"""Overlay the SUMO corridor on the original NGSIM orthophoto."""

import argparse
import hashlib
import json
import shutil
import tempfile
from pathlib import Path
import xml.etree.ElementTree as ET
import zipfile

import matplotlib
matplotlib.use('Agg')
import matplotlib.patheffects as effects
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
import numpy as np
from PIL import Image

from corridor.reconstruction.build_corridor import ROOT, points


TILE = 'aerial-ortho-photos/LA-UniversalCity'
SOURCE_URL = 'https://data.transportation.gov/api/views/8ect-6jqj/files/f67b7b30-9bc7-4944-b9e2-3b8aa2f881bc?download=true'
CORRIDOR = ROOT / 'corridor'
BOUNDS = (-147, 77, -41, 548)
STEP = .16
EXTERNAL = '#53e5ff'
INTERNAL = '#ffd65a'
STOPLINE = '#ff5daf'


def read_window(tiff_path, bbox):
    """Read the requested strips without decoding the entire historical TIFF."""
    Image.MAX_IMAGE_PIXELS = None
    with Image.open(tiff_path) as image:
        tags = image.tag_v2
        left, top, right, bottom = bbox
        if not (0 <= left < right <= image.width and 0 <= top < bottom <= image.height):
            raise ValueError(f'Image window outside source image: {bbox}, {image.size}')
        if (tags.get(259) != 1 or image.mode != 'RGB' or tags.get(284, 1) != 1
                or tags.get(258) != (8, 8, 8) or not tags.get(273)):
            return image.crop(bbox).convert('RGB'), image.size
        strip_rows = tags[278]
        crop = np.empty((bottom-top, right-left, 3), dtype=np.uint8)
        for strip in range(top//strip_rows, (bottom-1)//strip_rows+1):
            start = strip*strip_rows
            count = min(strip_rows, image.height-start)
            data = np.memmap(tiff_path, dtype=np.uint8, mode='r',
                             offset=tags[273][strip], shape=(count, image.width, 3))
            begin, end = max(top, start), min(bottom, start+count)
            crop[begin-top:end-top] = data[begin-start:end-start, left:right]
        return Image.fromarray(crop), image.size


def affine_settings(world, transform, bounds, step):
    a, d, b, e, c, f = world
    inverse_geo = np.linalg.inv([[a, d], [b, e]])
    local_to_pixel = np.linalg.inv(transform['matrix']) @ inverse_geo
    xmin, xmax, ymin, ymax = bounds
    # Transform pixel corner coordinates, taking the world file's pixel-center convention into account.
    base = ((np.array([xmin, ymax])-transform['sumo_offset_m']) @ local_to_pixel +
            (np.array(transform['global_origin_ft'])-[c, f]) @ inverse_geo + .5)
    linear = np.diag([step, -step]) @ local_to_pixel
    size = (round((xmax-xmin)/step), round((ymax-ymin)/step))
    w, h = size
    corners = base + np.array([[0,0],[0,h],[w,0],[w,h]]) @ linear
    low = np.floor(corners.min(axis=0)).astype(int)-2
    high = np.ceil(corners.max(axis=0)).astype(int)+2
    start = base-low
    coeff = [linear[0,0],linear[1,0],start[0],linear[0,1],linear[1,1],start[1]]
    return size, tuple(map(int, [*low,*high])), coeff


def registered_photo(archive, transform):
    with zipfile.ZipFile(archive) as source:
        world = [float(x) for x in source.read(TILE+'.tfw').splitlines() if x]
        size, bbox, coeff = affine_settings(world, transform, BOUNDS, STEP)
        with tempfile.NamedTemporaryFile(dir=archive.parent, suffix='.tif', delete=False) as temporary:
            tiff = Path(temporary.name)
        try:
            with source.open(TILE+'.tif') as input_file, tiff.open('wb') as output_file:
                shutil.copyfileobj(input_file, output_file, length=4*1024*1024)
            crop, source_size = read_window(tiff, bbox)
        finally:
            tiff.unlink()
    registered = crop.transform(size, Image.Transform.AFFINE, coeff, Image.Resampling.BICUBIC)
    bounds = [BOUNDS[0],BOUNDS[0]+size[0]*STEP,BOUNDS[3]-size[1]*STEP,BOUNDS[3]]
    return registered, bounds, {'source_url':SOURCE_URL,'tiff':TILE+'.tif','worldfile':world,
                               'source_size_px':list(source_size),'source_window_px':list(bbox),
                               'sumo_extent_m':bounds,'resolution_m_per_pixel':STEP,
                               'capture_date':'not stated in source TIFF metadata'}


def draw_review(image, extent, net, output):
    edges = net.findall('edge')
    ext = [points(lane.get('shape')) for edge in edges if edge.get('function')!='internal'
           for lane in edge.findall('lane')]
    junctions = {node.get('id'):node for node in net.findall('junction')
                 if node.get('type')=='traffic_light'}
    intersection_prefixes = tuple(f':{name}_' for name in [*junctions,'GAR'])
    interior = []
    for edge in edges:
        if edge.get('function')=='internal':
            collection = interior if edge.get('id').startswith(intersection_prefixes) else ext
            collection.extend(points(lane.get('shape')) for lane in edge.findall('lane'))
    bars = []
    for edge in edges:
        if edge.get('to') not in junctions:
            continue
        for lane in edge.findall('lane'):
            center = points(lane.get('shape'))
            dx, dy = center[-1] - center[-2]
            step = (float(lane.get('width','3.2'))/2-.05)*np.array([-dy,dx])/np.hypot(dx,dy)
            bars.append([center[-1]-step,center[-1]+step])

    fig = plt.figure(figsize=(9.2,19.2), facecolor='#f1f4f6')
    ax = fig.add_axes([.08,.045,.84,.865])
    ax.imshow(image,extent=extent,origin='upper')
    for lines, color, width in [(ext,EXTERNAL,1.05),(interior,INTERNAL,.85),(bars,STOPLINE,1.65)]:
        draw = LineCollection(lines,colors=color,linewidths=width,alpha=.92)
        draw.set_path_effects([effects.Stroke(linewidth=width+1.1,foreground='#132a38',alpha=.78),
                               effects.Normal()])
        ax.add_collection(draw)
    for key, node in junctions.items():
        x,y = float(node.get('x')),float(node.get('y'))
        shift=(34,30) if key=='J2' else (28,14)
        ax.annotate(key,xy=(x,y),xytext=(x+shift[0],y+shift[1]),color='white',fontsize=14,weight='bold',
                    ha='center',va='center',
                    bbox=dict(boxstyle='round,pad=.32',fc='#133345',ec='white',lw=.8),
                    arrowprops=dict(arrowstyle='-',color='white',lw=1.2))
    x0,y0 = extent[0]+10,extent[2]+12
    scale, = ax.plot([x0,x0+25],[y0,y0],color='white',lw=2)
    scale.set_path_effects([effects.Stroke(linewidth=4,foreground='#142d3c'),effects.Normal()])
    ax.text(x0+12.5,y0+4,'25 m',color='white',ha='center',fontsize=9,weight='bold',
            path_effects=[effects.withStroke(linewidth=2,foreground='#142d3c')])
    ax.set(xlim=extent[:2],ylim=extent[2:])
    ax.set_axis_off()
    fig.text(.08,.976,'Lankershim Boulevard',fontsize=26,weight='bold',color='#123044',va='top')
    fig.text(.081,.949,'J1–J4  |  SUMO geometry on the historical NGSIM orthophoto',
             fontsize=12,color='#405869',va='top')
    handles=[Line2D([0],[0],color=color,lw=2.7,label=label,
                    path_effects=[effects.Stroke(linewidth=4,foreground='#183040'),effects.Normal()])
             for color,label in [(EXTERNAL,'Lane centerline'),(INTERNAL,'Junction connection'),
                                 (STOPLINE,'Model stop line')]]
    fig.legend(handles=handles,loc='upper left',bbox_to_anchor=(.07,.934),ncol=3,
               frameon=False,fontsize=10,columnspacing=1.5)
    fig.text(.08,.021,'Imagery: U.S. DOT / FHWA NGSIM  •  Local SUMO coordinates  •  Model geometry review',
             fontsize=9,color='#405869')
    fig.savefig(output,dpi=250)
    plt.close(fig)
    return {'junctions':sorted(junctions),'lane_centerlines':len(ext),'internal_lanes':len(interior),
            'model_stopline_segments':len(bars)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--archive',type=Path,default=CORRIDOR/'sources/ngsim_ortho.zip')
    parser.add_argument('--network',type=Path,default=CORRIDOR/'network/corridor.net.xml')
    parser.add_argument('--review-dir',type=Path,default=CORRIDOR/'review')
    args = parser.parse_args()
    review = args.review_dir
    review.mkdir(parents=True,exist_ok=True)
    network = args.network
    transform = json.loads((ROOT/'configs/network/coordinate_transform.json').read_text('utf-8'))
    photo, extent, meta = registered_photo(args.archive, transform)
    photo.save(review/'corridor_historical_orthophoto.png')
    meta.update(draw_review(photo,extent,ET.parse(network).getroot(),
                            review/'corridor_historical_aerial_overlay.png'))
    meta['network_sha256']=hashlib.sha256(network.read_bytes()).hexdigest()
    (review/'corridor_historical_aerial_manifest.json').write_text(json.dumps(meta,indent=2),encoding='utf-8')


if __name__ == '__main__':
    main()
