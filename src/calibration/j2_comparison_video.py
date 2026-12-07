"""Render synchronized observed, baseline and candidate panels for one seed."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

from j2_evaluator import ROOT, dump, sha

RENDERER = ROOT / 'src/simulation/make_comparison.py'
DEFAULT_RESULTS = ROOT / 'outputs/experiments/j2_calibration/eval/calibration_result.json'
DEFAULT_VIDEO = ROOT / 'outputs/videos/14_j2_calibration_before_after.mp4'
FONT = Path('C:/Windows/Fonts/msyh.ttc')


def render_case(result, path, runs_directory):
    directory = Path(result['output_directory'])
    if not directory.is_dir():
        directory = runs_directory / directory.name
    subprocess.run([sys.executable, str(RENDERER), '--stage', 'render', '--four-approaches',
                    '--scenario-directory', str(directory), '--output-video', str(path)], check=True)
    return json.loads((directory/'manifest.json').read_text('utf-8'))['video']


def title_images(output, before, after, accepted):
    blue = '#20384d'
    font = lambda size: ImageFont.truetype(str(FONT), size)
    base = Image.new('RGB', (1920, 100), '#f4f6f8')
    draw = ImageDraw.Draw(base)
    draw.text((22, 8), 'J2 四进口仿真标定前后对比', font=font(27), fill=blue)
    draw.text((435, 12), f'同一配时、范围与时钟 · 种子 {before["seed"]} · 4 倍速',
              font=font(20), fill=blue)
    labels = ['实测轨迹', '标定前', '标定后' if accepted else '搜索候选']
    for index, label in enumerate(labels):
        draw.text((22+640*index, 56), label, font=font(25), fill=blue)
    for index, run in [(1, before), (2, after)]:
        params = run['parameters']
        subtitle = f'τ {params["tau"]:.3f} 秒   lcStrategic {params["lcStrategic"]:.3f}   J {run["objective"]:.3f}'
        draw.text((160+640*index, 60), subtitle, font=font(19), fill=blue)
    base.save(output / 'video_header.png')
    foot = Image.new('RGB', (1920, 42), '#f4f6f8')
    draw = ImageDraw.Draw(foot)
    draw.text((22, 7), '车辆速度  红 <0.5 米/秒  ·  橙 0.5–5 米/秒  ·  青 ≥5 米/秒'
              '     蓝线为入界  ·  棕色虚线为观测断面', font=font(18), fill=blue)
    foot.save(output / 'video_footer.png')


def comparison(results, target):
    import imageio_ffmpeg

    ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
    data = json.loads(results.read_text('utf-8'))
    before, after = data['baseline'], data['candidate']
    if before['seed'] != after['seed'] or not before['valid'] or not after['valid']:
        raise ValueError('The comparison requires two valid runs with the same seed')
    target.parent.mkdir(parents=True, exist_ok=True)
    pieces = results.parent / 'video_sources'
    pieces.mkdir(exist_ok=True)
    baseline = pieces / 'baseline.mp4'
    candidate = pieces / 'candidate.mp4'
    with ThreadPoolExecutor(max_workers=2) as executor:
        tasks = [executor.submit(render_case, result, path, results.parent / 'runs')
                 for result, path in [(before, baseline), (after, candidate)]]
        videos = [task.result() for task in tasks]
    if any((video['width'], video['height'], video['fps'], video['speedup']) != (1600, 1600, 10, 4)
           for video in videos):
        raise ValueError('Unexpected compared video geometry or time scale')
    title_images(pieces, before, after, data['accepted'])
    length = max(video['video_seconds'] for video in videos)
    filters = (
        '[0:v]split=3[obs0][before0][clock0];'
        '[obs0]crop=764:1306:24:178,scale=640:1094,tpad=stop_mode=clone:stop_duration=30[obs];'
        '[before0]crop=764:1306:812:178,scale=640:1094,tpad=stop_mode=clone:stop_duration=30[before];'
        '[1:v]crop=764:1306:812:178,scale=640:1094,tpad=stop_mode=clone:stop_duration=30[after];'
        '[clock0]crop=345:44:1130:16,tpad=stop_mode=clone:stop_duration=30[clock];'
        '[obs][before][after]hstack=inputs=3[panels];'
        '[2:v][clock]overlay=x=1553:y=2[header];'
        '[header][panels][3:v]vstack=inputs=3[video]'
    )
    subprocess.run([ffmpeg, '-v', 'error', '-y', '-i', str(baseline), '-i', str(candidate),
                    '-loop', '1', '-framerate', '10', '-i', str(pieces / 'video_header.png'),
                    '-loop', '1', '-framerate', '10', '-i', str(pieces / 'video_footer.png'),
                    '-filter_complex', filters, '-map', '[video]', '-t', str(length),
                    '-c:v', 'libx264', '-preset', 'fast', '-crf', '20', '-pix_fmt', 'yuv420p',
                    '-movflags', '+faststart', str(target)], check=True)
    subprocess.run([ffmpeg, '-v', 'error', '-xerror', '-i', str(target), '-f', 'null', '-'],
                   check=True)
    dump(results.parent / 'video_manifest.json', dict(video=str(target), sha256=sha(target), seed=before['seed'],
         seconds=length, protocol_sha256=data['protocol_sha256'],
         inputs={'baseline': str(baseline), 'candidate': str(candidate)}))
    print(f'VIDEO {target} ({length:.1f}s)')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--results', type=Path, default=DEFAULT_RESULTS)
    parser.add_argument('--video', type=Path, default=DEFAULT_VIDEO)
    args = parser.parse_args()
    comparison(args.results.resolve(), args.video.resolve())
