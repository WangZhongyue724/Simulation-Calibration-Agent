"""Image registration and inspectable evidence for the historical J2 video."""
from pathlib import Path
import sys, json, csv, argparse
ROOT=Path(__file__).resolve().parents[4]
P=ROOT/'outputs/experiments/signal_evidence/eval/video'
CLIP=P/'camera2_raw_extended_prefix.avi'
if not CLIP.is_file():
    CLIP=ROOT/'data/external/signal_archive/video'/CLIP.name
import cv2
import numpy as np
from PIL import Image,ImageDraw,ImageFont


def register():
    ortho=np.array(Image.open(ROOT/'data/external/historical_geometry/J2_orthorectified.png').convert('RGB').resize((800,1200)))
    video=np.array(Image.open(P/'lankershim-camera2-0830am-0845am_first.png').convert('RGB'))
    sift=cv2.SIFT_create(nfeatures=16000,contrastThreshold=.02)
    kp1,d1=sift.detectAndCompute(cv2.cvtColor(ortho,cv2.COLOR_RGB2GRAY),None)
    kp2,d2=sift.detectAndCompute(cv2.cvtColor(video,cv2.COLOR_RGB2GRAY),None)
    pairs=cv2.BFMatcher().knnMatch(d1,d2,k=2)
    matches=[a for a,b in pairs if a.distance<.72*b.distance]
    a=np.array([kp1[m.queryIdx].pt for m in matches],dtype=np.float32)
    b=np.array([kp2[m.trainIdx].pt for m in matches],dtype=np.float32)
    assert len(matches)>=8,len(matches)
    h,mask=cv2.findHomography(a,b,cv2.RANSAC,3)
    assert h is not None
    valid=mask.ravel().astype(bool)
    predicted=cv2.perspectiveTransform(a[:,None,:],h)[:,0,:]
    residual=np.linalg.norm(predicted-b,axis=1)
    world=h@np.array([[4,0,400],[0,-4,1200],[0,0,1]],float)
    result=dict(method='SIFT ratio .72; RANSAC 3px; static aerial/video registration, not time synchronization',
                matches=len(matches),inliers=int(valid.sum()),
                median_inlier_residual_px=float(np.median(residual[valid])),
                homography_half_ortho_to_video=h.tolist(),homography_sumo_xy_to_video=world.tolist())
    (P/'camera2_registration.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    pic=cv2.drawMatches(ortho,kp1,video,kp2,matches,None,matchesMask=valid.astype(int).tolist(),flags=2)
    Image.fromarray(pic).save(P/'camera2_static_matches.jpg')
    canvas=Image.fromarray(video);draw=ImageDraw.Draw(canvas);font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',14)
    def transform(x,y):
        q=world@np.array([x,y,1]);return tuple(q[:2]/q[2])
    for y in [60,100,106.3,126,147.4,165,200]:
        aa,bb=transform(-25,y),transform(25,y)
        draw.line([aa,bb],fill='cyan',width=1);draw.text(bb,f'y={y}',fill='yellow',font=font)
    canvas.save(P/'camera2_registered_grid.png')
    print(json.dumps(result,indent=2),flush=True)


def align_clock():
    sys.path.insert(0,str(ROOT/'src/simulation'))
    from make_comparison import get_data,T0
    d=get_data().sort_values(['vehicle_id','global_time']).copy()
    dx=d.groupby('vehicle_id').x.diff(3)
    dy=d.groupby('vehicle_id').y.diff(3)
    norm=np.hypot(dx,dy)
    d['ux']=dx/norm;d['uy']=dy/norm
    refine='--refine' in sys.argv
    d=d[(d.global_time%(100 if refine else 1000)==0)&(d.v_vel*.3048>1.5)&(norm>.3)].copy()
    d['sec']=((d.global_time-T0)/100).astype(int)
    H=np.array(json.loads((P/'camera2_registration.json').read_text())['homography_sumo_xy_to_video'])
    footprints={}
    for sec,g in d.groupby('sec'):
        # Front-center convention; sample inside the body, not only its edge.
        pts=[]
        for z in g.itertuples():
            for f in [.2,.5,.8]:
                for lat in [-.25,0,.25]:
                    pts.append([z.x-z.ux*z.v_length*.3048*f-z.uy*z.v_width*.3048*lat,
                                z.y-z.uy*z.v_length*.3048*f+z.ux*z.v_width*.3048*lat])
        xy=cv2.perspectiveTransform(np.array(pts,dtype=float)[:,None,:],H)[:,0,:]
        good=(xy[:,0]>8)&(xy[:,0]<632)&(xy[:,1]>95)&(xy[:,1]<275)
        footprints[int(sec)]=np.rint(xy[good]).astype(int)
    cap=cv2.VideoCapture(str(CLIP))
    fps=cap.get(cv2.CAP_PROP_FPS)
    masks={};pending={};n=0
    # Six-frame (0.6s nominal) difference highlights moving vehicles.
    while True:
        ok,frame=cap.read()
        if not ok:break
        if n%100 in [47,53]:
            gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
            key=n//100
            if n%100==47:pending[key]=gray
            elif key in pending:
                diff=cv2.absdiff(gray,pending.pop(key))
                diff=cv2.GaussianBlur(diff,(3,3),0)
                mask=cv2.dilate((diff>12).astype(np.uint8),np.ones((5,5),np.uint8))
                masks[int(key*10+5)]=mask
        n+=1
    cap.release()
    result=[]
    deltas=range(-1208,-1191) if refine else range(-3500,2501,10)
    for delta in deltas:
        hits=total=anchors=0
        for video_s,mask in masks.items():
            pts=footprints.get(video_s*10+delta)
            if pts is None or len(pts)<9:continue
            hits+=int(mask[pts[:,1],pts[:,0]].sum());total+=len(pts);anchors+=1
        if anchors>=20:
            result.append(dict(video_zero_sim_seconds=delta/10,moving_body_hit_rate=hits/total,
                               points=total,anchors=anchors))
    result.sort(key=lambda z:-z['moving_body_hit_rate'])
    suffix='_refined' if refine else ''
    with (P/f'video_trajectory_clock_search{suffix}.csv').open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=result[0]);w.writeheader();w.writerows(result)
    summary=dict(fps=fps,decoded_frames=n,decoded_seconds=n/fps,
                 best=result[:10],method='Moving trajectory body points versus 0.6s image differences; no RSM used',
                 status='Clock matching candidate; requires visual identity checks')
    (P/f'video_clock_search{suffix}.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
    print(json.dumps(summary,indent=2),flush=True)


def inspect_frames():
    sys.path.insert(0,str(ROOT/'src/simulation'))
    from make_comparison import get_data,T0
    d=get_data().sort_values(['vehicle_id','global_time']).copy()
    d['dx']=d.groupby('vehicle_id').x.diff(3)
    d['dy']=d.groupby('vehicle_id').y.diff(3)
    H=np.array(json.loads((P/'camera2_registration.json').read_text())['homography_sumo_xy_to_video'])
    cap=cv2.VideoCapture(str(CLIP))
    font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',13)
    times=[120,160,180,220,260,280,320,360,400,420]
    out=P/'identity_checks';out.mkdir(exist_ok=True)
    montage=Image.new('RGB',(1280,5*300),'white')
    lamp=Image.new('RGB',(1200,5*180),'white');ld=ImageDraw.Draw(lamp)
    n=0;targets={s*10:s for s in times}
    while True:
        ok,frame=cap.read()
        if not ok:break
        if n in targets:
            s=targets[n];i=times.index(s)
            im=Image.fromarray(cv2.cvtColor(frame,cv2.COLOR_BGR2RGB))
            im.save(out/f'raw_frame_{n:05d}.png')
            pic=im.copy();draw=ImageDraw.Draw(pic)
            rows=d[d.global_time==T0+(s-120)*1000]
            for z in rows.itertuples():
                q=H@np.array([z.x,z.y,1]);u,v=q[:2]/q[2]
                if not (8<u<632 and 90<v<285):continue
                draw.ellipse((u-3,v-3,u+3,v+3),outline='cyan',width=1)
                draw.text((u+2,v-13),str(z.vehicle_id),font=font,fill='yellow',stroke_width=1,stroke_fill='black')
            draw.text((10,8),f'AVI frame {n}; candidate sim t={s-120}s',font=font,fill='yellow',stroke_width=1,stroke_fill='black')
            pic.save(out/f'overlay_frame_{n:05d}.png')
            montage.paste(pic.resize((640,480)).resize((640,300)),((i%2)*640,(i//2)*300))
            for j,box in enumerate([(370,235,410,275),(175,125,215,165),(145,130,185,170)]):
                x=(i%2)*600+j*200;y=(i//2)*180
                lamp.paste(im.crop(box).resize((160,160),Image.Resampling.NEAREST),(x,y))
                ld.text((x,y+161),f't={s-120} ROI{j+1}',font=font,fill='black')
        n+=1
        if n>max(targets):break
    cap.release()
    montage.save(P/'camera2_identity_montage.jpg')
    lamp.save(P/'camera2_lamp_temporal_montage.png')
    print('Saved identity and lamp frames',flush=True)


def lamp_search():
    cap=cv2.VideoCapture(str(P/'camera2_raw_extended_prefix.avi'))
    nr=np.zeros((480,640),np.int32);ng=nr.copy();n=0;frames=0
    while True:
        ok,im=cap.read()
        if not ok:break
        if n%10==0:
            b,g,r=cv2.split(im.astype(np.int16))
            nr+=(r-g>18)&(r-b>12)&(r>60)
            ng+=(g-r>12)&(g-b>-10)&(g>55)
            frames+=1
        n+=1
    cap.release()
    score=np.minimum(nr,ng)
    score[:60]=0;score[320:]=0
    order=np.argsort(score.ravel())[::-1]
    points=[]
    for k in order:
        y,x=np.unravel_index(k,score.shape)
        if score[y,x]<6:break
        if any((x-z['x'])**2+(y-z['y'])**2<8**2 for z in points):continue
        points.append(dict(x=int(x),y=int(y),red_frames=int(nr[y,x]),green_frames=int(ng[y,x])))
        if len(points)==40:break
    (P/'lamp_color_candidates.json').write_text(json.dumps(dict(frames=frames,points=points),indent=2),encoding='utf-8')
    im=Image.open(P/'identity_checks/raw_frame_01800.png').convert('RGB');draw=ImageDraw.Draw(im)
    font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',12)
    for i,z in enumerate(points):
        x,y=z['x'],z['y'];draw.ellipse((x-4,y-4,x+4,y+4),outline='magenta')
        draw.text((x+3,y),str(i+1),fill='yellow',font=font,stroke_width=1,stroke_fill='black')
    im.save(P/'lamp_color_candidates.png')
    print(json.dumps(points[:15],indent=2),flush=True)


if __name__=='__main__':
    if '--clock' in sys.argv:align_clock()
    elif '--inspect' in sys.argv:inspect_frames()
    elif '--lamps' in sys.argv:lamp_search()
    else:register()
