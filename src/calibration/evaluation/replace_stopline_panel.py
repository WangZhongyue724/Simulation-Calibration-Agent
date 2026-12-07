"""Replace only panel C of an existing four-panel network figure."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import shutil

from PIL import Image, ImageChops

from src.calibration.evaluation.plot_network_metrics import configure_fonts, plt


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def draw_panel(output, aerial, lines, old_east, trial_line, size):
    configure_fonts()
    fig = plt.figure(figsize=(size[0]/200,size[1]/200), dpi=200)
    fig.text(.08,.94,'(c) 历史影像与停车线 · 东口移线试验',fontsize=15,fontweight='bold')
    overview = fig.add_axes([.065,.18,.51,.70])
    detail = fig.add_axes([.60,.30,.37,.51])
    background = plt.imread(aerial)
    for ax, bounds in [(overview,(-34,39,97,160)), (detail,(11,24.5,127,143))]:
        ax.imshow(background,extent=(-100,100,0,300),alpha=.91)
        ax.set_xlim(*bounds[:2])
        ax.set_ylim(*bounds[2:])
        ax.set_xlabel('X (m)', fontsize=8)
        ax.tick_params(labelsize=8)
    overview.set_ylabel('Y (m)',fontsize=8)
    for key, val in lines.items():
        if key == 'E':
            continue
        overview.plot(*zip(*val['line']),lw=1.8,color='#087a67' if key == 'W' else '#db9b35')
    for ax in (overview, detail):
        ax.plot(*zip(*old_east),lw=1.8,color='#f0b750',ls='--',label='原东口线')
        ax.plot(*zip(*trial_line),lw=2.1,color='#137dd9',label='历史白边试验线')
        ax.scatter(*zip(*trial_line),s=9,color='#137dd9',zorder=4)
    detail.set_title('东口放大 · 车流向左',loc='left',fontsize=10)
    detail.legend(loc='upper center',bbox_to_anchor=(.5,-.19),frameon=False,fontsize=8,ncol=2)
    fig.text(.10,.07,'西口为历史参考线，南北为现有几何线。东口三车道分别内移约 3.02、4.04、5.06 m。',fontsize=8.6)
    fig.text(.10,.025,'试验线沿配准影像可见斑马线外侧白边判读，遮挡段外推，待用多周期首车复核。',fontsize=8.6)
    fig.savefig(output, dpi=200, facecolor='white')
    plt.close(fig)


def replace(folder, aerial, reference, scope, rect):
    folder, aerial, reference, scope = map(Path, (folder, aerial, reference, scope))
    target = folder/'j2_network_reconstruction_4panel.png'
    panel = folder/'03_stopline_and_section_offsets.png'
    manifest = folder/'visual_manifest.json'
    backup = folder/'before_east_stopline_replacement'
    backup.mkdir(exist_ok=True)
    for item in (target, panel, manifest):
        if not (backup/item.name).exists():
            shutil.copy2(item,backup/item.name)
    raw = json.loads(scope.read_text(encoding='utf-8'))
    lines = json.loads(reference.read_text(encoding='utf-8'))['stopline_references']
    a,b,c,d = rect
    pending = folder/'panel_c_new.png'
    draw_panel(pending,aerial,lines,lines['E']['line'],raw['line'],(c-a,d-b))
    original = Image.open(backup/target.name).convert('RGB')
    updated = original.copy()
    with Image.open(pending) as rendered:
        updated.paste(rendered.convert('RGB'),(a,b))
    diff = ImageChops.difference(original,updated).getbbox()
    if diff is None or not (a <= diff[0] <= diff[2] <= c and b <= diff[1] <= diff[3] <= d):
        raise ValueError('Composite replacement must change only panel C')
    temp = folder/'network_4panel_new.png'
    updated.save(temp)
    temp.replace(target)
    pending.replace(panel)
    record = json.loads((backup/manifest.name).read_text(encoding='utf-8'))
    record['panel_sources']['c'] = dict(title='历史影像与停车线 · 东口移线试验',
        path=aerial.as_posix(),sha256=digest(aerial),reference=reference.as_posix(),
        reference_sha256=digest(reference),trial_geometry=scope.as_posix(),
        trial_geometry_sha256=digest(scope),status='historical_crosswalk_edge_trial',pixel_rectangle=list(rect))
    for item in record['files']:
        if item['path'] in (target.name, panel.name):
            item['sha256'] = digest(folder/item['path'])
    manifest.write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--folder',type=Path,required=True)
    parser.add_argument('--aerial',type=Path,required=True)
    parser.add_argument('--reference',type=Path,required=True)
    parser.add_argument('--scope',type=Path,required=True)
    parser.add_argument('--rect',nargs=4,type=int,required=True)
    args = parser.parse_args()
    replace(args.folder,args.aerial,args.reference,args.scope,args.rect)


if __name__ == '__main__':
    main()
