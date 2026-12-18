"""Day 16-D. Offline replay or held-out observation only. No move/gripper calls."""
import argparse,os,math,runpy,json,zipfile,io,tempfile
from pathlib import Path
import numpy as np
from PIL import Image
H=Path(__file__).resolve().parent
v=runpy.run_path(str(H/'25_occlusion_test.py'))
cv=v['cv']
T,S=cv['NAMES']
C=cv['CAMS']

def fit(pts,shape):
 mask=np.zeros(shape,bool);mask[tuple(pts.T)]=1
 y,x=np.where(mask)
 outer=np.zeros_like(mask)
 for t in np.unique(y):
  h=x[y==t];outer[t,h.min()]=outer[t,h.max()]=True
 for t in np.unique(x):
  h=y[x==t];outer[h.min(),t]=outer[h.max(),t]=True
 y,x=np.where(outer)
 keep=(x>1)&(x<shape[1]-2)&(y>1)&(y<shape[0]-2)
 p=np.array([y[keep],x[keep]]).T
 if len(p)<50:return
 center=np.median(p,axis=0)
 for _ in range(8):
  b=p-center;dist=np.maximum(np.linalg.norm(b,axis=1),1e-6);rad=np.median(dist)
  w=1/(1+((dist-rad)/3)**2)
  center+=np.linalg.lstsq(np.c_[b/dist[:,None],np.ones(len(p))]*w[:,None],(dist-rad)*w,rcond=None)[0][:2]
 b=p-center;dist=np.linalg.norm(b,axis=1);rad=np.median(dist)
 good=abs(dist-rad)<3
 angles=np.arctan2(b[good,0],b[good,1])
 coverage=len(np.unique(np.floor((angles+np.pi)*8/np.pi).astype(int)%16))
 if 17<=rad<=31 and coverage>=9 and good.mean()>=.5 and np.all(center>=0) and np.all(center<shape):
  return center.tolist(),round(float(rad),2),coverage

def recover(images,cams):
 original=v['detect'](images,cams)
 r=dict(before=original['status'],reason=original.get('reason'),targets=original['targets'],status='REOBSERVE')
 if T not in r['targets']:return r
 tomato=r['targets'][T]
 z=tomato['point_xyz'][2]
 if not .49<z<.54:return r
 if original['status']=='MATCHED':
  if abs(original['targets'][S]['point_xyz'][2]-z)<=.018:r['status']='MATCHED'
  return r
 front=[f['pixel'] for f in original['candidates'][0] if f['name']==S]
 a=images[1];options=[];r['tested']=[]
 for pts in cv['components']((np.ptp(a,axis=2)<25)&(a.min(2)>55)):
  h,w=np.ptp(pts,axis=0)+1
  if not (28<=w<=65 and 26<=h<=65 and .60<=h/w<=1.5):continue
  circ=fit(pts,a.shape[:2])
  if circ is None:continue
  center,rad,coverage=circ
  if math.dist(center,tomato['pixels'][1])<2*rad:continue
  for pt in front:
   pair=[pt,center]
   g=cv['geometry'](cams,pair)
   if not g:continue
   dz=abs(g['point_xyz'][2]-z)
   r['tested'].append(dict(pixels=pair,height_gap_mm=round(dz*1000,2),radius=rad,sectors=coverage))
   # Same tabletop and similar upright cans in this specific task only.
   if dz<=.018 and math.dist(g['point_xyz'][:2],tomato['point_xyz'][:2])>.065:
    options.append(dict(pixels=pair,**g))
 if len(options)==1:
  r['targets'][S]=options[0];r['status']='REVIEW'
 return r

def analyze(read):
 cal=json.loads(read('calibration.json'))
 cams=[cal[c] for c in C]
 ims=[np.array(Image.open(io.BytesIO(read(c+'.png'))).convert('RGB'),dtype=np.int16) for c in C]
 if any(i.shape!=(320,320,3) for i in ims) or any(c['calibration']['status']!='valid' or c['image_size']!=[320,320] for c in cams):raise ValueError('invalid view')
 return recover(ims,cams)

def live(seed,d):
 os.environ.update(MUJOCO_GL='egl',PYOPENGL_PLATFORM='egl',UNI_ROBOT_AGENT_CACHE_DIR='/mnt/data/cache/ura')
 from uni_robot_agent import DeploymentConfig,Session,SessionConfig,deploy
 p=json.loads((H/'day15f_prepare.json').read_text())
 task=Path(p['candidate']).resolve()
 if not (p['ready'] and p['fixed_state_removed'] and task.parent.parent==H and task.parent.name.startswith('day15f_') and task.name=='libero-10-0' and (task/'task.md').is_file()):raise ValueError('check Day 15F')
 capture=runpy.run_path(str(H/'08_object_localization.py'))['capture']
 cfg=DeploymentConfig(integration='robouse',task='libero-10-0',task_dir=task,runtime_profile='libero',deploy_gpu=0,seed=seed)
 with deploy(cfg) as env:
  with Session(SessionConfig(integration='robouse',env_url=env.url,no_sam3=True,output_dir=str(d))) as s:
   try:capture(s,d)
   finally:s.finish()
 cal=json.loads((d/'capture.json').read_text())['response']['extra']['camera_calibration']
 (d/'calibration.json').write_text(json.dumps({n:cal[n] for n in C}))
 return analyze(lambda k:(d/k).read_bytes())

def main():
 ap=argparse.ArgumentParser()
 ap.add_argument('--simulate',action='store_true',help='Observe new seeds 10-14 only')
 ap.add_argument('--reports',type=Path,default=H)
 a=ap.parse_args()
 out=Path(tempfile.mkdtemp(prefix='day16d_',dir=H))
 rows=[]
 if not a.simulate:
  for path in ['day16b_v22w__qq.zip','day16b_2jmi2rws.zip']:
   with zipfile.ZipFile(a.reports/path) as z:
    for row in json.loads(z.read('report.json')):
     seed=row['seed']
     r=analyze(lambda k:z.read(f'seed_{seed}/initial/'+k))
     rows.append(dict(seed=seed,**r))
     print(seed,r['before'],'->',r['status'],r.get('tested',[]))
 else:
  for seed in range(10,15):
   d=out/f'seed_{seed}';d.mkdir()
   try:r=live(seed,d)
   except Exception as e:
    print('ERROR',seed,str(e)[:400]);rows.append(dict(seed=seed,status='ERROR',error=type(e).__name__));break
   rows.append(dict(seed=seed,**r))
   print(seed,r['before'],'->',r['status'])
 dest=out.with_suffix('.zip')
 with zipfile.ZipFile(dest,'w',zipfile.ZIP_DEFLATED) as z:
  z.writestr('report.json',json.dumps(rows,ensure_ascii=False,indent=2))
  for f in out.glob('seed_*/*'):
   if f.name in ('agentview.png','robot0_eye_in_hand.png','calibration.json'):z.write(f,f.relative_to(out))
 print('报告包',dest)
if __name__=='__main__':main()
