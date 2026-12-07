from pathlib import Path
import urllib.request,json,struct
P=Path(__file__).resolve().parents[4]/'outputs/experiments/signal_evidence/eval/video'
d=json.loads((P/'official_video_catalog.json').read_text('utf-8'));size=int(d['blobFileSize']);bid=d['blobId']
urls=[f'https://data.transportation.gov/api/views/uv3e-y54k/files/{bid}?download=true',
      'https://data.transportation.gov/download/uv3e-y54k/application%2Fx-zip-compressed']
data=None
for url in urls:
 try:
  req=urllib.request.Request(url,headers={'Range':f'bytes={size-65536}-{size-1}'})
  with urllib.request.urlopen(req,timeout=30) as r:
   print('Response',r.status,r.geturl(),r.headers.get('Content-Range'),flush=True)
   if r.status!=206:continue
   data=r.read();endpoint=url
  if data:break
 except Exception as e:print(type(e).__name__,str(e),flush=True)
if data is None:raise RuntimeError('No range-capable official endpoint')
(P/'video_zip_tail.bin').write_bytes(data)
entries=[];i=0
while True:
 i=data.find(b'PK\x01\x02',i)
 if i<0:break
 h=struct.unpack_from('<4s6H3I5H2I',data,i);nl,el,cl=h[10:13]
 raw=data[i+46:i+46+nl];name=raw.decode('utf-8' if h[3]&2048 else 'cp437')
 comp,uncomp,offset=h[8],h[9],h[-1]
 extra=data[i+46+nl:i+46+nl+el];k=0
 while k+4<=len(extra):
  tag,n=struct.unpack_from('<HH',extra,k);vals=extra[k+4:k+4+n]
  if tag==1:
   q=0
   if uncomp==0xffffffff:uncomp=struct.unpack_from('<Q',vals,q)[0];q+=8
   if comp==0xffffffff:comp=struct.unpack_from('<Q',vals,q)[0];q+=8
   if offset==0xffffffff:offset=struct.unpack_from('<Q',vals,q)[0]
  k+=4+n
 entries.append({'name':name,'method':h[4],'compressed':comp,'uncompressed':uncomp,'local_header_offset':offset})
 i+=46+nl+el+cl
(P/'official_video_members.json').write_text(json.dumps({'url':endpoint,'archive_bytes':size,'entries':entries},indent=2),encoding='utf-8')
for e in entries:print(e,flush=True)
