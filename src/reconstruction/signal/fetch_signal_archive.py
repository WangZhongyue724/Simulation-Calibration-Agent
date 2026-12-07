"""Inspect original official signal-timing attachment for additional evidence."""
from pathlib import Path
import urllib.request,struct,zipfile,io,json,hashlib
P=Path(__file__).resolve().parents[3]/'outputs/experiments/signal_evidence/eval'
url='https://data.transportation.gov/api/views/8ect-6jqj/files/0bfd5672-08e8-4a89-929f-10ecf25bad22?download=true'
req=urllib.request.Request(url,headers={'Range':'bytes=126014300-144875846'})
with urllib.request.urlopen(req,timeout=60) as response:
    if response.status!=206:raise RuntimeError('Expected partial response')
    data=response.read()
assert data[:4]==b'PK\x03\x04'
head=struct.unpack_from('<4s5H3I2H',data,0);method=head[3];size=head[7];nl,el=head[-2:]
assert method==0
name=data[30:30+nl].decode();payload=data[30+nl+el:30+nl+el+size]
z=zipfile.ZipFile(io.BytesIO(payload));bad=z.testzip();assert bad is None,bad
names=z.namelist();(P/'official_signal_archive_members.json').write_text(json.dumps({'url':url,'outer_member':name,'crc':'passed','members':names},ensure_ascii=False,indent=2),encoding='utf-8')
for n in names:
    if '088' in n and not n.endswith('/'):
        dst=P/'downloads/additional_official'/Path(n).name;dst.parent.mkdir(parents=True,exist_ok=True)
        dst.write_bytes(z.read(n));print(n,'->',dst.name,flush=True)
print('All members',len(names),flush=True)
