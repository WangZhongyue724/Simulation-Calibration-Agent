"""Bounded official archive download and frame inventory; no inferred clock labels."""
from pathlib import Path
import urllib.request, json, struct, zlib, hashlib, sys, subprocess
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[4]
P = ROOT / 'outputs/experiments/signal_evidence/eval/video'
INDEX = json.loads((P/'official_video_members.json').read_text('utf-8'))
import imageio_ffmpeg


def get_range(a, b):
    req = urllib.request.Request(INDEX['url'], headers={'Range': f'bytes={a}-{b}'})
    response = urllib.request.urlopen(req, timeout=60)
    if response.status != 206:
        raise RuntimeError('Server ignored bounded range request')
    expected = f'bytes {a}-{b}/'
    if not response.headers.get('Content-Range', '').startswith(expected):
        raise RuntimeError('Unexpected content range')
    return response


def download():
    entry = next(e for e in INDEX['entries'] if e['name'].endswith('/lankershim-camera2-0830am-0845am.avi'))
    h = get_range(entry['local_header_offset'], entry['local_header_offset']+1023).read()
    header = struct.unpack_from('<4s5H3I2H', h)
    assert header[0] == b'PK\x03\x04' and entry['method'] == 8
    start = entry['local_header_offset']+30+header[-2]+header[-1]
    count = min(entry['compressed'], 256*1024*1024)
    target = P/'camera2_raw_extended_prefix.avi'
    decompressor = zlib.decompressobj(-15)
    received = 0
    with get_range(start, start+count-1) as response, target.open('wb') as out:
        while True:
            data = response.read(4*1024*1024)
            if not data:
                break
            out.write(decompressor.decompress(data))
            received += len(data)
            if received % (16*1024*1024) == 0:
                print('Downloaded compressed MiB', received//1024//1024, flush=True)
    assert received == count
    result = dict(url=INDEX['url'], member=entry['name'],
                  compressed_bytes_received=received, complete_member=decompressor.eof,
                  output_bytes=target.stat().st_size, output_sha256=hashlib.sha256(target.read_bytes()).hexdigest(),
                  absolute_clock_verified=False)
    (P/'camera2_extended_provenance.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result, indent=2), flush=True)


def thumbnails():
    out = P/'camera2_frames'
    out.mkdir(exist_ok=True)
    clip = P / 'camera2_raw_extended_prefix.avi'
    if not clip.is_file():
        clip = ROOT / 'data/external/signal_archive/video' / clip.name
    cmd = [imageio_ffmpeg.get_ffmpeg_exe(), '-y', '-v', 'info', '-i',
           str(clip), '-vf', 'fps=1/20',
           str(out/'sample_%03d.png')]
    run = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
    (P/'camera2_extended_decode.log').write_text(run.stderr, encoding='utf-8')
    files = sorted(out.glob('sample_*.png'))
    assert files, run.stderr
    # fps filter chooses frames near the midpoint of each 20-second interval.
    # Exact timestamps must be read from selected-frame metadata for later analysis.
    font = ImageFont.truetype('C:/Windows/Fonts/arial.ttf', 17)
    for page in range((len(files)+11)//12):
        canvas = Image.new('RGB', (1280, 4*265), 'white')
        draw = ImageDraw.Draw(canvas)
        for j, file in enumerate(files[page*12:(page+1)*12]):
            im = Image.open(file).convert('RGB').resize((320, 240))
            x, y = (j%4)*320, (j//4)*265
            canvas.paste(im, (x,y))
            draw.text((x+4,y+241), f'{file.stem} (~{(page*12+j)*20+10}s AVI)', font=font, fill='black')
        canvas.save(P/f'camera2_contact_{page+1}.jpg')
    print('Frames',len(files),'decoder return',run.returncode, flush=True)


if __name__ == '__main__':
    if '--download' in sys.argv:
        download()
    thumbnails()
