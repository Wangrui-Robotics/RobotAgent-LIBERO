"""Day 27-B. Offline replay, optional custom LIBERO simulation on seed 56."""
from pathlib import Path
import argparse,runpy,zipfile,hashlib,json,math,io,tempfile
import numpy as np
from PIL import Image
H=Path(__file__).resolve().parent
src=H/'67_no_hold_pair.py'
if hashlib.sha256(src.read_bytes()).hexdigest()!='4951fe70fceb903b684c284d55eeb55bbbeaba6641f7dead35084df49dd840ff':
    raise SystemExit('请核对 67_no_hold_pair.py')
d=runpy.run_path(str(src))
b=d['b']
cv,v,T,S,clone=[b[k] for k in ('cv','v','T','S','clone')]
check=d['check']

def recover(images,cams,log):
    r=b['recover'](images,cams,log)
    if r['status']!='REVIEW' or S not in r['targets'] or T not in r['targets']:return r
    if len(log.get('cap_fronts',[]))!=1 or log.get('cap_options')!=[]:return r
    front=log['cap_fronts'][0]
    orig,prior=r['targets'][S]['pixels']
    if math.dist(front,orig)>2:return r
    im=np.asarray(images[1],dtype=np.int16)
    centers=[]
    for threshold in (65,80,95):
        candidates=[]
        for pts in cv['components']((np.ptp(im,axis=2)<25)&(im.min(2)>threshold)):
            h,w=np.ptp(pts,axis=0)+1
            if pts[:,1].max()!=im.shape[1]-1 or not (30<=h<=65 and 22<=w<=60):continue
            fit=v['fit'](pts,im.shape[:2])
            if not fit:continue
            center,rad,sectors=fit
            if 20<=rad<=29 and sectors>=10 and center[1]+rad>=im.shape[1] and math.dist(center,prior)<=3:
                candidates.append(center)
        if len(candidates)!=1:return r
        centers.append(candidates[0])
    if max(math.dist(x,y) for x in centers for y in centers)>1.5:return r
    pixel=np.rint(np.median(centers,axis=0)).astype(int).tolist()
    pair=[front,pixel]
    g=cv['geometry'](cams,pair)
    if not g or max(g['reprojection_errors_px'])>1 or g['ray_angle_deg']<20:return r
    if abs(g['point_xyz'][2]-r['targets'][T]['point_xyz'][2])>.008:return r
    candidate=dict(r,status='MATCHED',reason=None,targets={T:r['targets'][T],S:dict(pixels=pair,**g)})
    b['sim']['validate'](candidate)
    log.update(fallback=True,edge_centers=centers,edge_option=candidate['targets'][S])
    return candidate

policy=dict(b['policy'],make_trial=clone(b['policy']['make_trial'],prev=dict(b['prev'],recover=recover)))
run=clone(d['run'],policy=policy)
def replay(path,plan):
    with zipfile.ZipFile(path) as z:
        check(json.loads(z.read('plan.json'))==plan,'计划不匹配')
        for n in range(50,60):
            p=f'direct/seed_{n}/initial/'
            c=json.loads(z.read(p+'calibration.json'))
            cams=[c[k] for k in v['C']]
            raw=[z.read(p+k+'.png') for k in v['C']]
            images=[np.asarray(Image.open(io.BytesIO(x)).convert('RGB'),dtype=np.int16) for x in raw]
            log={}
            old=b['recover'](images,cams,{})
            new=recover(images,cams,log)
            print(n,old['status'],'->',new['status'],log.get('edge_option',''))
            if n==56:
                check('edge_option' in log,'无法可靠复核边缘罐盖')
                ref=hashlib.sha256(b''.join(raw)).hexdigest()
            else:check(old['targets']==new['targets'] and old['status']==new['status'],'原结果改变')
        return ref

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source',type=Path,default=H/'day24c_seed11_dqe13f4m.zip')
    ap.add_argument('--archive',type=Path,default=H/'day27a_5dbmoz62.zip')
    ap.add_argument('--simulate',action='store_true')
    args=ap.parse_args()
    plan,skills=b['batch']['load'](args.source)
    ref=replay(args.archive,plan)
    d['controller']()
    policy['make_trial']({},{})
    print('离线预检通过，补测仅 Seed 56，直接释放')
    if not args.simulate:return
    cfg=json.loads((H/'day15f_prepare.json').read_text())
    task=Path(cfg['candidate']).resolve()
    check(cfg['ready'] and cfg['fixed_state_removed'] and task.parent.parent==H
          and task.parent.name.startswith('day15f_') and task.name=='libero-10-0'
          and (task/'task.md').is_file(),'任务副本异常')
    import uni_robot_agent as sdk
    out=Path(tempfile.mkdtemp(prefix='day27b_',dir=H))
    r=run(56,out,task,skills,sdk)
    r['same_initial']=ref==r.get('view_hash')
    r['alignment']=b['alignment'](out,56)
    print('Seed 56',r['outcome'],r.get('evaluation'),r.get('error'),'初始图一致',r['same_initial'])
    versions=dict(b['EXPECTED'])
    for p in [H/'64_cap_recovery.py',H/'65_release_hold.py',src,Path(__file__)]:versions[p.name]=b['digest'](p)
    save(out,plan,[r],versions)
SEEDS=(56,)
def save(out,plan,rows,versions):
    counts={k:sum(r['outcome']==k for r in rows) for k in ('PASS','STOP','FAIL','ERROR','REVIEW')}
    good=[r['evaluation']['steps'] for r in rows if r['outcome']=='PASS']
    summary=dict(experiment='edge_cap_direct',seeds=SEEDS,completed=len(rows),remaining=len(SEEDS)-len(rows),counts=counts,
                 model_called=False,reply_sha256=b['batch']['DIGEST'],source_hashes=versions,
                 distinct_initial_pairs=len({r['view_hash'] for r in rows if 'view_hash' in r}),
                 mean_pass_steps=sum(good)/len(good) if good else None,
                 fallback_count=sum(r['live_detector'].get('fallback') is True for r in rows),
                 lift_count=sum('lift_steps' in r['pose_recovery'] for r in rows),rows=rows)
    if [r['seed'] for r in rows]==list(SEEDS):summary['success_rate']=len(good)/len(SEEDS)
    tmp=out/'writing.tmp'
    with zipfile.ZipFile(tmp,'w',zipfile.ZIP_DEFLATED) as z:
        for k,v in [('plan.json',plan),('summary.json',summary)]:
            f=out/k
            f.write_text(json.dumps(v,ensure_ascii=False,indent=2),encoding='utf8')
            z.write(f,k)
        for r in rows:
            d=out/f"seed_{r['seed']}"
            for pat in ('metrics.json','initial_state.json','scan_start.json','vertical.json','after_vertical.json',
                        '*.png','initial/*.png','A/*.png','B/*.png','*/calibration.json'):
                for f in d.glob(pat):
                    if f.is_file():z.write(f,f.relative_to(out))
    tmp.replace(out.with_suffix('.zip'))
    print('已完成',len(rows),'/',len(SEEDS),counts,'报告',out.with_suffix('.zip'),flush=True)
    if 'success_rate' in summary:print('单组补测通过率',format(summary['success_rate'],'.1%'))

if __name__=='__main__':main()
