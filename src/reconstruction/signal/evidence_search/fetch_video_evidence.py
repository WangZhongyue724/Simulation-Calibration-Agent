from pathlib import Path
import urllib.request,json,struct,zlib,subprocess,sys,hashlib
ROOT=Path(__file__).resolve().parents[4]
P=ROOT/'outputs/experiments/signal_evidence/eval/video'
index=json.loads((P/'official_video_members.json').read_text('utf-8'));URL=index['url']
import imageio_ffmpeg
ffmpeg=imageio_ffmpeg.get_ffmpeg_exe()
def fetch(a,b):
 req=urllib.request.Request(URL,headers={'Range':f'bytes={a}-{b}'})
 with urllib.request.urlopen(req,timeout=45) as r:
  assert r.status==206
  return r.read()

def member(e,limit=None):
 h=fetch(e['local_header_offset'],e['local_header_offset']+1023)
 fields=struct.unpack_from('<4s5H3I2H',h);assert fields[0]==b'PK\x03\x04'
 start=e['local_header_offset']+30+fields[-2]+fields[-1]
 n=e['compressed'] if limit is None else min(limit,e['compressed'])
 comp=fetch(start,start+n-1);decomp=zlib.decompressobj(-15);body=decomp.decompress(comp)
 return body,{'member':e['name'],'downloaded_compressed_prefix_bytes':len(comp),
   'complete_member':decomp.eof,'archive_total_bytes':index['archive_bytes'],
   'url':URL,'prefix_sha256':hashlib.sha256(body).hexdigest()}

results=[]
for e in index['entries']:
 name=e['name'].split('/')[-1]
 if name.endswith('.pdf'):
  body,meta=member(e);assert meta['complete_member'] and len(body)==e['uncompressed']
  (P/'official_video_metadata.pdf').write_bytes(body);results.append(meta)
 elif name in ['lankershim-camera2-0830am-0845am.avi','lankershim-camera3-0830am-0845am.avi',
               'lankershim-camera2-0830am-0845am-processed.avi']:
  body,meta=member(e,3*1024*1024)
  target=P/('prefix_'+name);target.write_bytes(body);results.append(meta)
  image=P/(name.replace('.avi','_first.png'))
  cmd=[ffmpeg,'-y','-v','warning','-i',str(target),'-frames:v','1',str(image)]
  run=subprocess.run(cmd,capture_output=True,text=True,timeout=45)
  (P/(name+'.decode.log')).write_text(run.stderr,encoding='utf-8')
  print(name,'prefix',len(body),'frame_return',run.returncode,'image',image.exists(),flush=True)
(P/'video_prefix_provenance.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
