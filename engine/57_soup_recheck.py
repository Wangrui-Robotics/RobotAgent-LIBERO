"""Day 25-B. Offline localization replay; optional independent Seed 24 simulation only."""
import argparse,io,json,math,runpy,tempfile,types,zipfile
from pathlib import Path
import numpy as np
from PIL import Image
H=Path(__file__).resolve().parent
batch=runpy.run_path(str(H/'56_layout_eval.py'))
sim=batch['sim']
v=sim['v']
cv=v['cv']
T,S=cv['NAMES']
check=batch['check']

def recover(images,cams,log):
    r=v['recover'](images,cams)
    log.update(before=r['status'],reason=r.get('reason'),fallback=False)
    if r['status']!='REOBSERVE' or T not in r['targets']:return r
    orig=v['v']['detect'](images,cams)
    front,wrist=orig['candidates']
    if any(t['name']==S for t in front) or len(wrist)!=2:return r
    tomato=r['targets'][T]
    a,b=images
    # A narrow, contiguous blue stripe below a lid. Do not accept multiple matches.
    def silver(im):
        return cv['components']((np.ptp(im,axis=2)<25)&(im.min(2)>55))
    fronts=[]
    for pts in silver(a):
        top,left=pts.min(0);bottom,right=pts.max(0)
        h,w=bottom-top+1,right-left+1
        if not (19<=w<=40 and .39<=h/w<=.8 and .52<=len(pts)/(h*w)<=.94):continue
        y,x=np.rint(pts.mean(0)).astype(int).tolist()
        if math.dist([y,x],tomato['pixels'][0])<w:continue
        band=a[bottom+1:bottom+6,max(0,x-w//3):x+w//3+1]
        if band.shape[:2]!=(5,2*(w//3)+1):continue
        red,green,blue=band.transpose(2,0,1)
        frac=((blue>red+17)&(blue>green+12)).mean(1)
        if min(frac[:2])>=.90 and .36<=frac.mean()<.45:
            fronts.append(([y,x],frac.tolist()))
    log['fronts']=fronts
    if len(fronts)!=1:return r
    options=[]
    for pts in silver(b):
        lo,le=pts.min(0);hi,ri=pts.max(0)
        if not (30<=ri-le+1<=65 and 26<=hi-lo+1<=65):continue
        circ=v['fit'](pts,b.shape[:2])
        if not circ:continue
        center,rad,sectors=circ
        if sectors<12 or math.dist(center,tomato['pixels'][1])<2*rad:continue
        if sum(math.dist(center,w['pixel'])<=3 for w in wrist)!=1:continue
        pair=[fronts[0][0],[round(x) for x in center]]
        g=cv['geometry'](cams,pair)
        if not g or max(g['reprojection_errors_px'])>2 or g['ray_angle_deg']<15:continue
        p,q=g['point_xyz'],tomato['point_xyz']
        if abs(p[2]-q[2])>.010 or math.dist(p[:2],q[:2])<=.065:continue
        options.append(dict(pixels=pair,**g))
    log['options']=options
    if len(options)!=1:return r
    result=dict(r,status='MATCHED',targets={T:tomato,S:options[0]},reason=None)
    sim['validate'](result)
    log['fallback']=True
    return result

def replay(path):
    rows=[]
    with zipfile.ZipFile(path) as z:
        for seed in range(20,25):
            d=f'seed_{seed}/initial/'
            c=batch['read'](z,d+'calibration.json')
            cams=[c[k] for k in v['C']]
            ims=[np.array(Image.open(io.BytesIO(z.read(d+k+'.png'))).convert('RGB'),dtype=np.int16) for k in v['C']]
            check(all(i.shape==(320,320,3) for i in ims) and all(k['calibration']['status']=='valid' and k['image_size']==[320,320] for k in cams),'图像或标定无效')
            log=dict(seed=seed)
            result=recover(ims,cams,log)
            log.update(after=result['status'],targets=result['targets'])
            rows.append(log)
            print(seed,log['before'],'->',log['after'],'补充规则',log['fallback'])
            if log['fallback']:print('汤罐候选',result['targets'][S])
    return rows

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--archive',type=Path,default=H/'day25a_1xk5dy2m.zip')
    ap.add_argument('--source',type=Path,default=H/'day24c_seed11_dqe13f4m.zip')
    ap.add_argument('--simulate',action='store_true')
    args=ap.parse_args()
    rows=replay(args.archive)
    check(all(r['before']=='MATCHED' and r['after']=='MATCHED' and not r['fallback'] for r in rows[:4])
          and rows[4]['fallback'],'离线对照未通过，停止')
    if not args.simulate:
        print('仅完成离线定位，未执行抓取')
        return
    plan,skills=batch['load'](args.source)
    cfg=json.loads((H/'day15f_prepare.json').read_text())
    path=Path(cfg['candidate']).resolve()
    check(cfg['ready'] and cfg['fixed_state_removed'] and path.parent.parent==H and path.parent.name.startswith('day15f_')
          and path.name=='libero-10-0' and (path/'task.md').is_file(),'任务副本异常')
    import uni_robot_agent as sdk
    out=Path(tempfile.mkdtemp(prefix='day25b_',dir=H))
    live={}
    # Only replace the local detector in this trial. No archived coordinates enter the live controller.
    fn=sim['trial']
    trial=types.FunctionType(fn.__code__,dict(fn.__globals__,v=dict(v,recover=lambda i,c:recover(i,c,live))))
    run=batch['run_one']
    one=types.FunctionType(run.__code__,dict(run.__globals__,sim=dict(sim,trial=trial)))
    row=one(24,out,path,skills,sdk)
    row.update(live_detector=live,offline_replay=rows,diagnostic_retest=True)
    save=batch['save']
    types.FunctionType(save.__code__,dict(save.__globals__,SEEDS=(24,)))(out,plan,[row])
    print('Seed 24 单独补测',row['outcome'],row.get('error') or row.get('evaluation'),live)
    if row['outcome']!='PASS':raise SystemExit(1)

if __name__=='__main__':main()
