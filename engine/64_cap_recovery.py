"""Day 26-B. Fixed custom LIBERO simulation policy, paired localization retest."""
import argparse, hashlib, json, runpy, tempfile, zipfile
from pathlib import Path
H=Path(__file__).resolve().parent
import math
SEEDS=(33,35,38)
EXPECTED={'57_soup_recheck.py': '5dd783cac54edae7731be4d447e10cdd8bf979df1368879293fac91840738fe8', '59_gripper_check.py': '39a0ec297ae1d1ff723a360e18e9442d8701c303996e136dbcd886820ea84fc0', '56_layout_eval.py': '903788aa6560eafb023d2c46789ab893411d4b620ef43367356fb190534bccc7', '54_plan_sim.py': 'c8c23cadd884d11868dea819b0095ca4047a68b8cad04ff0805bd6fe70e1aebf', '62_high_align.py': '8a95e37f78295c3c3e0c3831348649339bf530526430c38d58ffdcdae54f6540', '55_text_to_sim.py': '2d7dcaf568321e70b160fb1c81aaf5e8406154835c9c44fba08839ca688c6e9f'}
def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

for name,expected in EXPECTED.items():
    if digest(H/name)!=expected:
        raise SystemExit('脚本与 Day 25-G 版本不同，请检查 '+name)
g=runpy.run_path(str(H/'62_high_align.py'))
policy,batch,sim,run=(g[k] for k in ('policy','batch','sim','run'))

import io
import numpy as np
from PIL import Image
prev=policy['prev']
v,cv,T,S=map(prev.get,('v','cv','T','S'))
clone=policy['clone']

def recover(images,cams,log):
    r=prev['recover'](images,cams,log)
    if r['status'] not in ('REVIEW','REOBSERVE') or T not in r['targets']:return r
    tomato=r['targets'][T]
    if not str(r.get('reason')).startswith(S):return r
    a,b=[np.asarray(im,dtype=np.int16) for im in images]
    def components(im):
        return cv['components']((np.ptp(im,axis=2)<25)&(im.min(2)>55))
    fronts=[]
    for t in components(a):
        h,w=np.ptp(t,axis=0)+1
        if not (11<=h<=26 and 21<=w<=50):continue
        # Use upper cap rows only: the milk carton can join the bottom of the mask.
        top=int(t[:,0].min())
        q=t[t[:,0]<top+9]
        if not (22<=np.ptp(q[:,1])+1<=34 and len(q)>=145):continue
        y,x=top+6,round(float(q[:,1].mean()))
        if math.dist([y,x],tomato['pixels'][0])<40 or x<17 or x+17>=320 or y+20>=320:continue
        red,green,blue=a[y+3:y+20,x-16:x+17].transpose(2,0,1)
        mask=(blue>red+17)&(blue>green+12)
        if mask.sum()<10 or not any(np.all(mask.sum(1)[i:i+3]>=2) for i in range(len(mask)-2)):continue
        fronts.append([y,x])
    log['cap_fronts']=fronts
    if len(fronts)!=1:return r
    options=[]
    for pts in components(b):
        h,w=np.ptp(pts,axis=0)+1
        if not (30<=w<=65 and 26<=h<=65):continue
        fit=v['fit'](pts,b.shape[:2])
        if not fit:continue
        center,rad,sectors=fit
        if sectors<11 or not 20<=rad<=29 or math.dist(center,tomato['pixels'][1])<2*rad:continue
        pair=[fronts[0],list(map(round,center))]
        if S in r['targets'] and any(math.dist(x,y)>2 for x,y in zip(pair,r['targets'][S]['pixels'])):continue
        geo=cv['geometry'](cams,pair)
        if not geo or max(geo['reprojection_errors_px'])>1 or geo['ray_angle_deg']<20:continue
        if abs(geo['point_xyz'][2]-tomato['point_xyz'][2])>.008:continue
        options.append(dict(pixels=pair,**geo))
    log['cap_options']=options
    if len(options)!=1:return r
    result=dict(r,status='MATCHED',reason=None,targets={T:tomato,S:options[0]})
    sim['validate'](result)
    log.update(fallback=True,cap_recovered=True)
    return result

policy=dict(policy,make_trial=clone(policy['make_trial'],prev=dict(prev,recover=recover)))
run=clone(run,policy=policy)

def replay(archive,plan):
    ref={}
    with zipfile.ZipFile(archive) as z:
        s=json.loads(z.read('summary.json'))
        batch['check'](json.loads(z.read('plan.json'))==plan and [r['seed'] for r in s['rows']]==list(range(30,40)),'基线不匹配')
        for row in s['rows']:
            seed=row['seed']
            d=f'seed_{seed}/initial/'
            c=json.loads(z.read(d+'calibration.json'))
            cams=[c[k] for k in v['C']]
            raw=[z.read(d+k+'.png') for k in v['C']]
            batch['check'](hashlib.sha256(b''.join(raw)).hexdigest()==row['view_hash'],'初始图校验失败')
            ims=[np.asarray(Image.open(io.BytesIO(x)).convert('RGB'),dtype=np.int16) for x in raw]
            old=prev['recover'](ims,cams,{})
            log={}
            new=recover(ims,cams,log)
            print(seed,old['status'],'->',new['status'],log.get('cap_options',[]))
            if old['status']=='MATCHED':
                batch['check'](new['targets']==old['targets'],'原选点改变')
            if seed in SEEDS:
                batch['check'](log.get('cap_recovered') is True,'未找到唯一可靠候选，停止')
                ref[seed]=row['view_hash']
    return ref

def alignment(out,seed):
    p=out/f'seed_{seed}'/'metrics.json'
    if not p.is_file():return None
    try:
        m=json.loads(p.read_text())
        check=m.get('soup_release_check')
        if not check:return None
        moves=[a for a in m['actions'] if a['stage'].startswith('soup_align_')]
        return dict(steps=sum(a['steps'] for a in moves),xy_mm=math.hypot(*check['offset_mm'][:2]),
                    height_mm=check['height_above_rim_mm'])
    except (OSError,ValueError,KeyError,TypeError):
        return None

def save(out,plan,rows,versions):
    counts={k:sum(r['outcome']==k for r in rows) for k in ('PASS','STOP','FAIL','ERROR','REVIEW')}
    good=[r['evaluation']['steps'] for r in rows if r['outcome']=='PASS']
    summary=dict(experiment='cap_recovery_retest',seeds=SEEDS,completed=len(rows),remaining=len(SEEDS)-len(rows),counts=counts,
                 model_called=False,reply_sha256=batch['DIGEST'],source_hashes=versions,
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
    if 'success_rate' in summary:print('三组补测通过率',format(summary['success_rate'],'.1%'))

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source',type=Path,default=H/'day24c_seed11_dqe13f4m.zip')
    ap.add_argument('--simulate',action='store_true')
    ap.add_argument('--archive',type=Path,default=H/'day26a_fycf136y.zip')
    a=ap.parse_args()
    plan,skills=batch['load'](a.source)
    ref=replay(a.archive,plan)
    sim['controller']()
    policy['make_trial']({},{})
    versions=dict(EXPECTED)
    versions[Path(__file__).name]=digest(Path(__file__))
    print('离线预检通过，固定计划，种子',SEEDS)
    if not a.simulate:return
    cfg=json.loads((H/'day15f_prepare.json').read_text())
    task=Path(cfg['candidate']).resolve()
    batch['check'](cfg['ready'] and cfg['fixed_state_removed'] and task.parent.parent==H
                   and task.parent.name.startswith('day15f_') and task.name=='libero-10-0'
                   and (task/'task.md').is_file(),'任务副本异常')
    import uni_robot_agent as sdk
    out=Path(tempfile.mkdtemp(prefix='day26b_',dir=H))
    rows=[]
    for seed in SEEDS:
        print('开始 Seed',seed,flush=True)
        r=run(seed,out,task,skills,sdk)
        r['alignment']=alignment(out,seed)
        r['same_initial']=r.get('view_hash')==ref[seed]
        print('与原布局一致',r['same_initial'])
        rows.append(r)
        print(seed,r['outcome'],r.get('error') or r.get('stopped') or r.get('evaluation'))
        save(out,plan,rows,versions)
if __name__=='__main__':main()
