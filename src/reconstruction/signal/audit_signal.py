from pathlib import Path
import sys,json,re,csv,math
import numpy as np,pandas as pd
ROOT=Path(__file__).resolve().parents[3]
P=ROOT/'outputs/experiments/signal_evidence/eval'
sys.path.insert(0,str(ROOT/'src/simulation'))
from make_comparison import get_data,T0,crossings

def output(name,rows):
    if rows:
        with (P/name).open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)

def events():
    d=get_data();rows=[]
    approaches={'S':('y',106.3,1,1,19),'N':('y',147.4,-1,-22,1),
                'E':('x',20,-1,130,142),'W':('x',-25,1,113,126)}
    exits={'S':('y',100,-1,-14,6),'N':('y',160,1,-1,15),
           'E':('x',21,1,112,130),'W':('x',-25.5,-1,128,145)}
    phases={('S','N'):2,('S','W'):5,('N','S'):6,('N','E'):1,
            ('E','W'):3,('E','S'):3,('W','N'):4,('W','E'):4}
    for ident,g in d.groupby('vehicle_id'):
        g=g.sort_values('global_time')
        for side,gate in approaches.items():
            if side=='E' and int(g.o_zone.iloc[0])!=103:continue
            if side=='W' and int(g.o_zone.iloc[0])!=111:continue
            c=crossings(g,*gate)
            if not c:continue
            t,i,a=c[0];sec=(t-T0)/1000
            if not 0<=sec<300:continue
            prior=g.iloc[:i+1]
            if side=='N' and not ((prior.y>158)&(prior.x<1)).any():continue
            if side=='S' and not ((prior.y<95)&(prior.x>1)).any():continue
            x=[]
            for out,exitgate in exits.items():
                if out==side:continue
                xx=crossings(g,*exitgate)
                x += [(tm,out) for tm,_,_ in xx if t<tm<t+120000]
            if not x:continue
            tm,out=min(x)
            if (side,out) not in phases:continue # exclude right turns
            speed=(g.iloc[i].v_vel+a*(g.iloc[i+1].v_vel-g.iloc[i].v_vel))*.3048
            rows.append({'trajectory':f'S1-{ident}','side':side,'exit':out,'phase':phases[(side,out)],
                't':sec,'speed_m_s':speed,'raw_movement':int(g.iloc[i].movement),
                'exit_time_s':(tm-T0)/1000})
    output('current_geometry_events.csv',rows)
    return rows

def records():
    f=ROOT/'data/external/signal_archive/RSM088-061605.txt';rows=[]
    for line in f.read_text().splitlines():
        z=line.split()
        if len(z)!=12 or not re.match(r'\d\d:\d\d:\d\d',z[0]):continue
        hh,mm,ss=map(int,z[0].split(':')); sec=hh*3600+mm*60+ss
        if 8*3600+24*60<=sec<=8*3600+40*60:
            rows.append({'time':z[0],'t':sec-(8*3600+30*60)+26,
                'plan':int(z[1]),'cycle':int(z[2]),'offset':int(z[3]),
                **{f'p{k+1}':int(v) for k,v in enumerate(z[4:])}})
    output('selected_rsm_records.csv',rows);return rows

def cycle(r,interpretation='green'):
    yellow={1:3,2:3.9,3:3.5,4:3.5,5:3,6:3.9,8:3.5}
    red={1:1,2:1.5,3:2.4,4:2.4,5:1,6:1.5,8:2.4}
    greens={p:max(0,r[f'p{p}']-(yellow[p]+red[p] if interpretation=='split' else 0)) for p in yellow}
    def length(p):return greens[p]+yellow[p]+red[p] if r[f'p{p}']>0 else 0
    ns=max(length(1)+length(2),length(5)+length(6))
    ew=max(length(3)+length(4),length(8))
    # Preserve recorded phase greens and clearances as evidence; compare closure.
    parts={}
    for p,t in [(1,0),(5,0),(2,ns-length(2)),(6,ns-length(6)),
                (3,ns),(4,ns+length(3))]:
        if r[f'p{p}']>0:parts[p]=(t,t+greens[p],t+greens[p]+yellow[p])
    return parts,ns+ew-r['cycle']

def search(e,rs):
    out=[]
    for meaning in ['green','split']:
        for shift in [-1,0,1]:
            for delta in np.arange(-100,100.01,.5):
                wrong=0;unknown=0;green=0;yellow=0
                for event in e:
                    best=None
                    for j,r in enumerate(rs):
                        k=j+shift
                        if not 0<=k<len(rs):continue
                        start=r['t']+delta
                        if start<=event['t']<start+r['cycle']:
                            parts,closure=cycle(rs[k],meaning)
                            a,b,c=parts.get(event['phase'],(-999,-999,-999));t=event['t']-start
                            best='g' if a<=t<b else 'y' if b<=t<c else 'r';break
                    if best is None:unknown+=1
                    elif best=='g':green+=1
                    elif best=='y':yellow+=1
                    else:wrong+=1
                out.append({'meaning':meaning,'record_shift':shift,'delta_s':delta,
                            'green':green,'yellow':yellow,'red':wrong,'unknown':unknown,'events':len(e)})
    out.sort(key=lambda z:(z['red']+z['unknown'],z['unknown'],-z['green']))
    output('reference_hypotheses.csv',out)
    return out

if __name__=='__main__':
    ev=events();rs=records()
    print('New local-manoeuvre events',len(ev))
    for p,g in pd.DataFrame(ev).groupby('phase'):
        print('Phase',p,'times',[round(t,1) for t in sorted(g.t)])
    result=search(ev,rs)
    print('Best',result[:5])
    for r in rs:print(r['time'],cycle(r)[1])
