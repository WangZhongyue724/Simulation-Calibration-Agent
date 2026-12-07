"""Rebuild the historical J2 geometry. Uses only Python standard library + SUMO netconvert."""
from pathlib import Path
import argparse,json,os,xml.etree.ElementTree as E,subprocess,csv,shutil
ROOT=Path(__file__).resolve().parents[3]
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output',type=Path,default=ROOT/'configs/network')
args=parser.parse_args()
O=args.output.resolve()
O.mkdir(parents=True,exist_ok=True)
def save(t,name):E.indent(t,space='  ');E.ElementTree(t).write(O/name,encoding='utf-8',xml_declaration=True)
def shape(points):return ' '.join(f'{x:.4f},{y:.4f}' for x,y in points)
g=json.loads((ROOT/'configs/network/geometry.json').read_text(encoding='utf8'))
# Combine the full-width start of the dual-left bay with the nearby driveway junction;
# do not introduce a fictitious extra upstream lane along the photographed median island.
for i in range(3):g['N_top'][i]['points'].append(g['N_up'][i]['points'][-1])
del g['N_up']
pos={'S':(12,35),'S_BAY':(10,65),'N':(-18,280),'N_BAY':(-10,174),'GAR':(-5,225),'J2':(0,126),'W':(-80,128),'E':(60,129),'GAR_END':(35,226)}
nodes=E.Element('nodes')
for name,(x,y) in pos.items():
 a={'id':name,'x':str(x),'y':str(y),'type':'traffic_light' if name=='J2' else 'priority' if name in ['S_BAY','N_BAY','GAR'] else 'dead_end'}
 if name=='J2':a.update({'tl':'J2','radius':'0','shape':'-24.5,110 0.7162,106.8799 16.6204,105.5623 19.4,130 20.5,141 9.9075,147.4014 -18.4787,147.3905 -25,128'})
 elif name in ['S','N','W','E']:
  a['shape']={'S':'-30,35 30,35 30,34.99 -30,34.99','N':'-35,280 30,280 30,280.01 -35,280.01','W':'-80,105 -80,155 -80.01,155 -80.01,105','E':'60,105 60,155 60.01,155 60.01,105'}[name]
 elif name in ['S_BAY','N_BAY']:a['radius']='0.1'
 E.SubElement(nodes,'node',a)
save(nodes,'j2.nod.xml')
endpoints={'S_up':('S','S_BAY'),'S_in':('S_BAY','J2'),'N_top':('N','GAR'),'N_mid':('GAR','N_BAY'),'N_in':('N_BAY','J2'),'J2_N_out':('J2','GAR'),'N_out':('GAR','N'),'J2_S_out':('J2','S'),'W_in':('W','J2'),'J2_W_out':('J2','W'),'E_in':('E','J2'),'J2_E_out':('J2','E'),'G_in':('GAR_END','GAR'),'G_out':('GAR','GAR_END')}
names={'S':'Lankershim Boulevard','N':'Lankershim Boulevard','J2_S':'Lankershim Boulevard','J2_N':'Lankershim Boulevard','W':'Campo de Cahuenga Way','J2_W':'Campo de Cahuenga Way','E':'Universal Hollywood Drive','J2_E':'Universal Hollywood Drive','G':'Office garage access'}
edges=E.Element('edges');mapping=[]
for name,lanes in g.items():
 if name not in endpoints:continue
 fr,to=endpoints[name];points=lanes[len(lanes)//2]['points'];attr={'id':name,'from':fr,'to':to,'numLanes':str(len(lanes)),'speed':'13.89' if not name.startswith('G_') else '5.56','priority':'1' if name.startswith('G_') else '3','spreadType':'center','shape':shape(points),'name':names.get(name.split('_')[0],names.get('_'.join(name.split('_')[:2]),'Lankershim Boulevard'))}
 e=E.SubElement(edges,'edge',attr)
 for i,l in enumerate(lanes):
  E.SubElement(e,'lane',{'index':str(i),'width':str(l['width']),'shape':shape(l['points']),'allow':'passenger bus truck motorcycle'})
  mapping.append({'edge':name,'SUMO_lane':f'{name}_{i}','原编号参考':l['raw'],'宽度_m':l['width'],'几何依据':'全球坐标轨迹+GIS标线' if name not in ['W_in','E_in','J2_W_out','J2_E_out','G_in','G_out'] else '官方历史正射影像人工量取/概化','限制':'上游代码不直接等同物理转向专用道；实际限速未取得'})
save(edges,'j2.edg.xml')
con=E.Element('connections')
def link(fr,i,to,j,**kw):E.SubElement(con,'connection',{'from':fr,'to':to,'fromLane':str(i),'toLane':str(j),**kw})
for i in range(4):link('S_up',i,'S_in',i)
for i in range(5):link('N_mid',i,'N_in',i+1)
for i in range(3):link('N_top',i,'N_mid',i);link('J2_N_out',i,'N_out',i)
link('N_top',2,'N_mid',3)
link('N_top',2,'G_out',0);link('J2_N_out',0,'G_out',0);link('G_in',0,'N_mid',4);link('G_in',0,'N_out',0)
old=E.parse(ROOT/'archive/legacy/j2_sumo/j2.con.xml').getroot()
for c in old:
 if c.get('tl')=='J2':E.SubElement(con,'connection',c.attrib.copy())
save(con,'j2.con.xml')
t=E.Element('tlLogics');tl=E.SubElement(t,'tlLogic',{'id':'J2','type':'static','programID':'0','offset':'0'});E.SubElement(tl,'phase',{'duration':'300','state':'r'*20,'name':'GEOMETRY_ONLY_NOT_REAL_SIGNAL'});save(t,'j2.tll.xml')
subprocess.run([shutil.which('netconvert') or 'netconvert','--node-files',str(O/'j2.nod.xml'),'--edge-files',str(O/'j2.edg.xml'),'--connection-files',str(O/'j2.con.xml'),'--tllogic-files',str(O/'j2.tll.xml'),'--output-file',str(O/'j2.net.xml'),'--offset.disable-normalization','true','--no-turnarounds','true','--junctions.corner-detail','8'],check=True)
add=E.Element('additional');fs=json.loads((ROOT/'configs/network/historical_markings.json').read_text('utf-8'))
for f in fs:
 if f['layer'] not in ['154','150']:continue
 for i,pts in enumerate(f['parts']):
  if len(pts)<2:continue
  # Retain only small local pieces; long primitives stay in the original GIS source.
  if not all(-105<=x<=105 and 0<=y<=300 for x,y in pts):continue
  E.SubElement(add,'poly',{'id':f'GIS_{f["id"]}_{i}','type':'historical_lane_marking' if f['layer']=='154' else 'historical_median_edge','color':'1,0.82,0.15' if f['layer']=='154' else '0.2,0.8,0.7','fill':'false','lineWidth':'0.10','layer':'2','shape':shape(pts)})
save(add,'historical_features.add.xml')
image=Path(os.path.relpath(ROOT/'data/external/historical_geometry/J2_orthorectified.png',O)).as_posix()
view=E.Element('viewsettings');E.SubElement(view,'scheme',{'name':'real world'});E.SubElement(view,'viewport',{'zoom':'150','x':'-5','y':'150'});E.SubElement(view,'decal',{'file':image,'centerX':'0','centerY':'150','width':'200','height':'300','rotation':'0','layer':'-100','screenRelative':'false'});save(view,'j2.view.xml')
c=E.Element('configuration');inp=E.SubElement(c,'input');E.SubElement(inp,'net-file',{'value':'j2.net.xml'});E.SubElement(inp,'additional-files',{'value':'historical_features.add.xml'});tm=E.SubElement(c,'time');E.SubElement(tm,'begin',{'value':'0'});E.SubElement(tm,'end',{'value':'300'});gui=E.SubElement(c,'gui_only');E.SubElement(gui,'gui-settings-file',{'value':'j2.view.xml'});save(c,'j2.sumocfg')
statistics=ROOT/'outputs/statistics' if O==ROOT/'configs/network' else O
with (statistics/'lanes_and_evidence.csv').open('w',encoding='utf-8-sig',newline='') as h:w=csv.DictWriter(h,fieldnames=mapping[0]);w.writeheader();w.writerows(mapping)
print('Historical geometry network built',len(endpoints),'edges',len(mapping),'ordinary lanes')
