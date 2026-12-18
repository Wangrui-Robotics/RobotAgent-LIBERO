"""Day 16-B. Custom LIBERO simulation only. No grasp, release or model calls."""
import argparse,json,os,runpy,tempfile,zipfile,math
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent
os.environ.update(MUJOCO_GL='egl',PYOPENGL_PLATFORM='egl',UNI_ROBOT_AGENT_CACHE_DIR='/mnt/data/cache/ura')
v=runpy.run_path(str(H/'25_occlusion_test.py'))
cv=v['cv']
obs=runpy.run_path(str(H/'08_object_localization.py'))
motion=runpy.run_path(str(H/'04_robot_motion.py'))
def pose(extra):
    st=extra['state']
    if st.get('ended') or st.get('native_steps',0)>=500:raise ValueError('episode ended or budget low')
    arm=st['arms']['arm']
    q=arm['control_pose']['quaternion']
    p=list(arm['control_pose']['position'])+motion['angles'](motion['unit'](q))
    if not all(map(math.isfinite,p)) or not .68<=p[2]<=.73: raise ValueError('unexpected height or pose')
    return p

def snap(s,path):
    path.mkdir()
    _,ims=obs['capture'](s,path)
    ext=json.loads((path/'capture.json').read_text())['response']['extra']
    cams=[ext['camera_calibration'][c] for c in cv['CAMS']]
    if any(c['calibration']['status']!='valid' or c['image_size']!=[320,320] for c in cams):raise ValueError('calibration')
    (path/'calibration.json').write_text(json.dumps(dict(zip(cv['CAMS'],cams))))
    return [np.array(im.convert('RGB'),dtype=np.int16) for im in ims],cams

def rim(a):
    # Only accept a full light rim with support on all four sides.
    mask=(a.min(2)>175)&(np.ptp(a,axis=2)<45)
    candidates=[]
    for pts in cv['components'](mask):
        y,x=pts.min(0); Y,X=pts.max(0)
        w,h=X-x+1,Y-y+1
        if not (105<=w<=205 and 105<=h<=205 and .75<=h/w<=1.25 and x>3 and X<316 and y>3 and Y<268):continue
        m=mask[y:Y+1,x:X+1]
        if min(m[:14].any(0).mean(),m[-14:].any(0).mean(),m[:,:14].any(1).mean(),m[:,-14:].any(1).mean())<.65:continue
        candidates.append([(int(y)+int(Y))/2,(int(x)+int(X))/2])
    return candidates[0] if len(candidates)==1 else None

def scan(s,d,row):
    ims,cams=snap(s,d/'initial')
    row['baseline']=cv['detect'](ims,cams)['status']
    result=v['detect'](ims,cams)
    row.update(cans=result['status'],targets=result['targets'],reason=result.get('reason'))
    initial,_=obs['call'](s,'view_env_state',{'step':-1},d/'initial_state.json')
    p=pose(initial['extra'])
    if math.dist(p[:3],[-.048,0,.705])>.04:raise ValueError('unexpected start position')
    angles=p[3:]
    if math.dist(angles,[-3.084,0,1.571])>.15:raise ValueError('unexpected orientation')
    views=[]; centers=[]
    for key,y in [('A',.218),('B',.305)]:
        goal=[-.065,y,.705]
        start=p[:3]
        count=math.ceil(math.dist(start,goal)/.028)
        for j in range(1,count+1):
            xyz=[a+(b-a)*j/count for a,b in zip(start,goal)]
            args=dict(profile='precision',max_steps=24,position_tolerance_m=.005,orientation_tolerance_rad=.05,
                      targets=[dict(arm='arm',pose=xyz+angles)])
            data,_=obs['call'](s,'move',args,d/f'{key}_{j}.json')
            ex=data['extra'];p=pose(ex);fb=ex['feedback']
            row['steps']=ex['state'].get('native_steps')
            if not fb.get('pose_reached') or fb.get('stop_reason')!='pose_reached' or math.dist(p[:3],xyz)>.006:
                raise ValueError(f"{key}_{j} stopped: {fb.get('stop_reason')}")
        imgs,cs=snap(s,d/key)
        views.append(cs[1]);centers.append(rim(imgs[1]))
    row['centers_yx']=centers
    candidate=cv['geometry'](views,centers) if all(centers) else None
    row['basket_candidate']=candidate
    row['basket']='REVIEW' if candidate else 'REOBSERVE'

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--simulate',action='store_true')
    ap.add_argument('--seeds',nargs='+',type=int,default=[5],choices=range(5,10))
    a=ap.parse_args()
    if len(set(a.seeds))!=len(a.seeds):ap.error('duplicate seed')
    cfg=json.loads((H/'day15f_prepare.json').read_text())
    task=Path(cfg['candidate']).resolve()
    if not (cfg['ready'] and cfg['fixed_state_removed'] and task.parent.parent==H and task.parent.name.startswith('day15f_') and task.name=='libero-10-0' and (task/'task.md').is_file()):ap.error('check Day 15F')
    if not a.simulate:print('检查通过，加 --simulate 启动仿真观测');return
    from uni_robot_agent import DeploymentConfig,Session,SessionConfig,deploy
    out=Path(tempfile.mkdtemp(prefix='day16b_',dir=H))
    rows=[]
    for seed in a.seeds:
        row={'seed':seed};rows.append(row)
        d=out/f'seed_{seed}';d.mkdir()
        print('采集',seed)
        try:
            config=DeploymentConfig(integration='robouse',task='libero-10-0',task_dir=task,runtime_profile='libero',deploy_gpu=0,seed=seed)
            with deploy(config) as env:
                with Session(SessionConfig(integration='robouse',env_url=env.url,no_sam3=True,output_dir=str(d))) as s:
                    try:scan(s,d,row)
                    finally:s.finish()
        except Exception as e:
            row['error']=type(e).__name__+' '+str(e)[:350]
        print(seed,row.get('baseline'),'->',row.get('cans'),row.get('basket'),row.get('error',''))
        (out/'report.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2))
        with zipfile.ZipFile(out.with_suffix('.zip'),'w',zipfile.ZIP_DEFLATED) as z:
            z.write(out/'report.json','report.json')
            for f in out.glob('seed_*/*/*'):
                if f.name in ('calibration.json','agentview.png','robot0_eye_in_hand.png') and f.parent.name in ('initial','A','B'):z.write(f,f.relative_to(out))
        print('报告包',out.with_suffix('.zip'))
        if 'error' in row:break
if __name__=='__main__':main()
