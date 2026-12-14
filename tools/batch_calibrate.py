#!/usr/bin/env python3
"""Container-side, isolated automatic bag calibration and static report."""
import argparse,csv,json,os,socket,subprocess,time,signal,html
from pathlib import Path
import numpy as np
import cv2,yaml

def fit(a,b):
    u,_,vt=np.linalg.svd((a-a.mean(0)).T@(b-b.mean(0)))
    r=vt.T@np.diag([1,1,np.linalg.det(vt.T@u.T)])@u.T
    t=b.mean(0)-r@a.mean(0)
    return r,t

def points(row,kind):
    return np.array([[float(row[f'{kind}{i}_{axis}']) for axis in 'xyz'] for i in range(4)])

def pcd(path):
    with open(path,'rb') as f:
        while True:
            line=f.readline()
            if not line:raise ValueError('missing PCD data')
            if line.startswith(b'DATA binary'):break
        return np.frombuffer(f.read(),'<f4').reshape(-1,3).copy()

def render(prefix,r,t,params,target):
    prefix=str(prefix)
    if not Path(prefix+'_centers.pcd').exists():prefix+='_first_success'
    image=cv2.imread(prefix+'_camera.jpg')
    if image is None:return False
    k=np.array([[params['fx'],0,params['cx']],[0,params['fy'],params['cy']],[0,0,1.]])
    distortion=np.array([params.get(x,0.) for x in ['k1','k2','p1','p2']]+[0.])
    overlay=image.copy()
    for suffix,color,size in [('_plane.pcd',(255,255,0),1),('_centers.pcd',(0,0,255),7)]:
        xyz=pcd(prefix+suffix).astype(float)
        if suffix=='_plane.pcd':
            _,indices=np.unique(np.floor(xyz/.006).astype(int),axis=0,return_index=True);xyz=xyz[indices]
        cam=xyz@r.T+t;cam=cam[cam[:,2]>.01]
        if not len(cam):continue
        uv,_=cv2.projectPoints(cam,np.zeros(3),np.zeros(3),k,distortion)
        for u,v in uv.reshape(-1,2):
            if not np.isfinite([u,v]).all():continue
            if 0<=u<image.shape[1] and 0<=v<image.shape[0]:
                pixel=(int(round(u)),int(round(v)))
                if size==1:cv2.circle(overlay,pixel,1,color,-1)
                else:cv2.drawMarker(overlay,pixel,color,cv2.MARKER_CROSS,16,2)
    cv2.imwrite(str(target),overlay)
    return True

def run(args):
    out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
    params=yaml.safe_load(Path(args.config).read_text())
    (out/'used_config.yaml').write_text(yaml.safe_dump(params))
    bags=sorted(Path(args.bags).glob('*.bag'))
    if not bags:raise ValueError('No .bag files in '+args.bags)
    # New master: no publication or parameter writes to the robot's master.
    with socket.socket() as sock:sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
    env=dict(os.environ,ROS_MASTER_URI=f'http://127.0.0.1:{port}',ROS_HOSTNAME='127.0.0.1')
    with (out/'roscore.log').open('w') as log:
        master=subprocess.Popen(['roscore','-p',str(port)],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            for _ in range(100):
                probe=subprocess.run(['rosparam','list'],env=env,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
                if probe.returncode==0:break
                if master.poll() is not None:raise RuntimeError('isolated ROS master failed')
                time.sleep(.1)
            else:raise RuntimeError('isolated ROS master timeout')
            subprocess.run(['rosparam','load',args.config,'/bag_eval'],env=env,check=True)
            scenes=[]
            for index,bag in enumerate(bags):
                prefix=out/f'scene_{index:03d}'
                print(f'[{index+1}/{len(bags)}] Automatically searching {bag.name}',flush=True)
                scene={'bag':str(bag),'prefix':str(prefix),'used':False}
                with Path(str(prefix)+'.log').open('w') as log:
                    process=subprocess.run(['/opt/ws/devel/lib/fast_calib/fast_calib_bag_detect',str(bag),str(prefix),str(args.frames),'1000000','--auto'],env=env,stdout=log,stderr=subprocess.STDOUT)
                if process.returncode:
                    scene['reason']=f'bag detection process failed ({process.returncode}); see scene log';scenes.append(scene);continue
                rows=list(csv.DictReader(open(str(prefix)+'.csv')))
                good=[]
                for row in rows:
                    if row['lidar_centers']!='4' or row['qr_centers']!='4' or float(row['camera_dt'])>.5:continue
                    a,b=points(row,'lidar'),points(row,'camera')
                    mismatch=max(abs(np.linalg.norm(a[i]-a[j])-np.linalg.norm(b[i]-b[j])) for i in range(4) for j in range(i))
                    if mismatch>.09:continue
                    rr,tt=fit(a,b)
                    if np.sqrt(np.mean(np.sum((a@rr.T+tt-b)**2,axis=1)))>.04:continue
                    good.append(row)
                scene['windows']=len(rows);scene['valid_windows']=len(good)
                if not good:
                    scene['reason']='No synchronized, geometrically supported four-hole window';scenes.append(scene);continue
                a=np.array([points(row,'lidar') for row in good]);b=np.array([points(row,'camera') for row in good])
                median=np.median(a,axis=0);deviation=np.sqrt(np.mean(np.sum((a-median)**2,axis=2),axis=1))
                mad=np.median(abs(deviation-np.median(deviation)))
                keep=deviation<=max(.03,float(np.median(deviation)+3*mad))
                scene.update(used=True,reason='ok',retained_windows=int(keep.sum()),lidar_centers=a[keep].mean(0).tolist(),camera_centers=b[keep].mean(0).tolist())
                scenes.append(scene)
            valid=[s for s in scenes if s['used']]
            report={'intrinsics_assumption':'Default configured intrinsics treated as valid; no intrinsic calibration performed','search':'Automatic multi-plane and connected-patch search; configured XYZ crop limits ignored','scenes':scenes,'valid_scene_count':len(valid)}
            if valid:
                a=np.concatenate([s['lidar_centers'] for s in valid]);b=np.concatenate([s['camera_centers'] for s in valid])
                r,t=fit(a,b);errors=np.linalg.norm(a@r.T+t-b,axis=1)
                report.update(Rcl=r.tolist(),Pcl=t.tolist(),camera_position_in_lidar_m=(-r.T@t).tolist(),fit_rms_mm=float(np.sqrt(np.mean(errors**2))*1000),quality_note='One target pose: limited cross-scene verification' if len(valid)==1 else 'Residuals measure consistency with configured camera intrinsics, not absolute accuracy')
                calibration={'cam_model':'Pinhole','cam_width':params.get('intrinsics_width',0),'cam_height':params.get('intrinsics_height',0),'scale':1.,'Rcl':r.ravel().tolist(),'Pcl':t.tolist()}
                for name in ['fx','fy','cx','cy']:calibration['cam_'+name]=params[name]
                for index,name in enumerate(['k1','k2','p1','p2']):calibration['cam_d'+str(index)]=params.get(name,0.)
                (out/'calibration.yaml').write_text(yaml.safe_dump(calibration,sort_keys=False))
                for scene in valid:
                    scene['projection']=Path(scene['prefix']).name+'_projection.png'
                    render(scene['prefix'],r,t,params,out/scene['projection'])
                # Orthographic views of the inferred camera origin in LiDAR axes.
                canvas=np.full((420,1200,3),255,np.uint8);position=-r.T@t*100
                for j,(x,y) in enumerate([(0,1),(0,2),(1,2)]):
                    origin=(j*400+200,210);extent=max(25.,abs(position[x])*1.3,abs(position[y])*1.3);scale=150/extent
                    cv2.arrowedLine(canvas,(j*400+30,210),(j*400+370,210),(100,100,100),1)
                    cv2.arrowedLine(canvas,(j*400+200,380),(j*400+200,40),(100,100,100),1)
                    cv2.circle(canvas,origin,5,(0,0,0),-1)
                    cv2.circle(canvas,(int(round(origin[0]+position[x]*scale)),int(round(origin[1]-position[y]*scale))),7,(0,0,255),-1)
                    cv2.putText(canvas,f'LiDAR {"XYZ"[x]}/{"XYZ"[y]} (cm)',(j*400+20,25),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,0,0),1)
                cv2.putText(canvas,'Camera position (cm): '+np.array2string(position,precision=2),(20,410),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,0,0),1)
                cv2.imwrite(str(out/'camera_position.png'),canvas)
            else:report['reason']='No valid scenes; calibration not produced'
            (out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            body=['<html><meta charset="utf-8"><title>Automatic calibration</title><body><h1>Automatic bag calibration</h1>',f'<p>{len(valid)} valid / {len(scenes)} recorded scenes. Configured intrinsics assumed valid.</p>']
            if valid:body.extend([f'<p>Fit RMS: {report["fit_rms_mm"]:.2f} mm. {report["quality_note"]}</p>','<a href="calibration.yaml">Calibration YAML</a><br><img width="1000" src="camera_position.png">'])
            for scene in scenes:
                body.append('<h2>'+html.escape(Path(scene['bag']).name)+'</h2><p>'+html.escape(scene['reason'])+f' ({scene.get("valid_windows",0)}/{scene.get("windows",0)} windows)</p>')
                image=scene.get('projection')
                if image:body.append('<img width="1000" src="'+html.escape(image)+'">')
                elif Path(scene['prefix']+'_camera.jpg').exists():body.append('<img width="700" src="'+Path(scene['prefix']).name+'_camera.jpg">')
            (out/'report.html').write_text('\n'.join(body+['</body></html>']))
            print(f'Valid scenes: {len(valid)}/{len(scenes)}; report: {out}/report.html',flush=True)
            return 0 if valid else 2
        finally:
            os.killpg(master.pid,signal.SIGTERM)
            try:master.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(master.pid,signal.SIGKILL);master.wait()

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags');parser.add_argument('output');parser.add_argument('config');parser.add_argument('--frames',type=int,default=20)
    args=parser.parse_args()
    if args.frames<1:parser.error('frames must be positive')
    raise SystemExit(run(args))
