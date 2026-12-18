"""Day 18-B. Two separate LIBERO episodes per seed, interactive simulation only."""
import math,argparse,json,runpy,tempfile,zipfile,types,statistics,traceback
from pathlib import Path
H=Path(__file__).resolve().parent

def assess(r,m):
    ev=r.get('evaluation') or {}
    acts=m.get('actions') or []
    last=acts[-1] if acts else {}
    stage=last.get('stage')
    signal=str(stage)+' 收到回合结束信号'
    err=r.get('error')
    if err and err!='EpisodeEnded '+signal:return 'ERROR'
    terminal=(stage=='soup_release' and last.get('tool')=='release') or (
        stage=='soup_settle' and last.get('tool')=='hold' and len(acts)>=2
        and acts[-2].get('stage')=='soup_release' and acts[-2].get('tool')=='release'
        and acts[-2].get('ended') is False
        and 0<last.get('native_steps',0)-acts[-2].get('native_steps',0)<=6)
    if r.get('stopped'):return 'SKIP'
    if ev.get('task_success') is False:return 'FAIL'
    n=ev.get('steps')
    checks=[ev.get('accepted') is True,ev.get('task_success') is True,ev.get('failure_category') is None,
        type(n)==int and 0<n<=520 and n==r.get('last_step')==last.get('native_steps'),
        terminal,last.get('ended') is True,last.get('reason')=='native_end',
        [a.get('stage') for a in acts if a.get('tool')=='release']==['tomato_release','soup_release'],
        r.get('terminal_signal') in (None,signal)]
    return 'PASS' if all(checks) else 'REVIEW'

def read_eval(folder):
    files=list(folder.glob('robouse_tools_*/result.json'))
    if len(files)!=1:return {}
    e=json.loads(files[0].read_text())
    return {k:e.get(k) for k in ('task_success','accepted','steps','failure_category','stop_reason')}

def save(out,rows,seeds):
    ok=[r for r in rows if r['status']=='PASS']
    summary=dict(seeds=seeds,completed=len(rows),passed=len(ok),
        mean_success_pick_steps=statistics.mean(r['last_step'] for r in ok) if ok else None,
        rows=rows)
    (out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
    dest=out.with_suffix('.zip')
    tmp=out/'writing.tmp'
    with zipfile.ZipFile(tmp,'w',zipfile.ZIP_DEFLATED) as z:
        z.write(out/'summary.json','summary.json')
        for d in out.glob('seed_*'):
            for f in [*d.glob('scan/*/*.png'),*d.glob('scan/*/calibration.json'),*d.glob('pick/*.png'),d/'pick/metrics.json',d/'scan/initial_state.json',d/'pick/initial/calibration.json']:
                if f.is_file():z.write(f,f.relative_to(out))
    tmp.replace(dest)
    print('已统计',len(rows),'计划',len(seeds),'通过',len(ok),'报告包',dest,flush=True)

def audit(path):
    with zipfile.ZipFile(path) as z:
        for r in json.loads(z.read('summary.json'))['rows']:
            k="seed_%s/pick/metrics.json"%r['seed']
            if k not in z.namelist():
                print(r['seed'],r['status'],r['scan'].get('reason','无抓取记录'))
                continue
            m=json.loads(z.read(k))
            print(r['seed'],r['status'],'->',assess(r,m),'步数',r.get('last_step'))
def clone(fn,**fields):
    return types.FunctionType(fn.__code__,dict(fn.__globals__,**fields),fn.__name__,fn.__defaults__,fn.__closure__)

def variant(mod,seed,r):
    # Modify only isolated copies of the simulation functions for the two retests.
    b=dict(mod['b']); v=dict(mod['v'])
    mod=dict(mod,b=b,v=v)
    if seed==15:
        base=b['pose']
        def pose(extra):
            st=extra['state'];arm=st['arms']['arm'];p=arm['control_pose']['position']
            if (st.get('native_steps')==0 and st.get('ended') is False and .679<=p[2]<.68
                and arm['gripper']>.95 and math.dist(p,[-.05871,-.0031,.67908])<.001):
                angles=b['motion']['angles'](b['motion']['unit'](arm['control_pose']['quaternion']))
                if math.dist(angles,[-3.084,0,1.571])<.05:
                    r['initial_exception_mm']=round(1000*(.68-p[2]),4)
                    return list(p)+angles
            return base(extra)
        b['pose']=pose
        b['scan']=clone(b['scan'],pose=pose)
    if seed==16:
        recover=v['recover']
        def reviewed(images,cams):
            res=recover(images,cams)
            if res['status']!='REVIEW':return res
            t=res['targets']['alphabet_soup']
            pair=[[int(round(x)) for x in pt] for pt in t['pixels']]
            g=b['cv']['geometry'](cams,pair)
            if (not g or max(g['reprojection_errors_px'])>1 or math.dist(g['point_xyz'],t['point_xyz'])>.003
                or abs(g['point_xyz'][2]-res['targets']['tomato_sauce']['point_xyz'][2])>.018):return res
            t.update(g,pixels=pair)
            r['recovery_pixels']=pair
            res['status']='REVIEWED' if not r.get('confirmed') else 'MATCHED'
            return res
        def scan_detect(images,cams):
            res=reviewed(images,cams)
            if res['status']=='REVIEWED':
                print('请复核当前扫描初始图，汤罐盖中心 行列',r['recovery_pixels'])
                if input('两图对应同一汤罐时输入 YES，否则回车跳过 > ').strip()=='YES':
                    r['confirmed']=True
                    res['status']='MATCHED'
            return res
        b['scan']=clone(b['scan'],v=dict(b['v'],detect=scan_detect))
        v['recover']=reviewed
    mod['trial']=clone(mod['trial'],b=b,v=v)
    return mod

def one(seed,out,task,mod,r):
    from uni_robot_agent import DeploymentConfig,Session,SessionConfig,deploy
    def episode(path,work):
        path.mkdir(parents=True)
        cfg=DeploymentConfig(integration='robouse',task='libero-10-0',task_dir=task,
                             runtime_profile='libero',seed=seed,deploy_gpu=0)
        with deploy(cfg) as env:
            with Session(SessionConfig(integration='robouse',env_url=env.url,no_sam3=True,output_dir=str(path))) as s:
                try:work(s)
                finally:s.finish()
    d=out/f'seed_{seed}';ref=d/'scan';pick=d/'pick'
    scan=r['scan']
    if seed in (15,16):
        r['retest']=True
        mod=variant(mod,seed,r)
        print('补测，初始图目录',ref/'initial')
    episode(ref,lambda s:mod['b']['scan'](s,ref,scan))
    r['scan_steps_separate']=scan['steps']
    if scan.get('cans')!='MATCHED' or not scan.get('basket_candidate'):
        r['status']='REOBSERVE';return
    xyz=mod['basket'](scan)
    scan['lids']=mod['validate'](dict(status=scan['cans'],targets=scan['targets']))
    r['basket_xyz']=xyz
    ns=mod['controller']()
    for k in 'AB':print('请核对篮口',ref/k/'robot0_eye_in_hand.png')
    fn=mod['trial']
    def ask(_):
        return input(f'Seed {seed} 两图篮口完整且无明显遮挡，输入 PICK 开始仿真；回车跳过 > ')
    trial=types.FunctionType(fn.__code__,dict(fn.__globals__,input=ask))
    def work(s):
        try:trial(s,pick,r,ns,ref,scan,xyz)
        except ns['EpisodeEnded'] as exc:
            if str(exc) not in ('soup_release 收到回合结束信号','soup_settle 收到回合结束信号'):raise
            r['terminal_signal']=str(exc)
    r['phase']='pick'
    try:episode(pick,work)
    finally:r['evaluation']=read_eval(pick)
    f=pick/'metrics.json'
    r['status']=assess(r,json.loads(f.read_text()) if f.exists() else {})

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--simulate',action='store_true')
    ap.add_argument('--seeds',nargs='+',type=int,default=[18,19],choices=range(50))
    ap.add_argument('--audit',type=Path)
    a=ap.parse_args()
    if a.audit:
        if a.simulate:ap.error('audit cannot run simulation')
        return audit(a.audit)
    if len(set(a.seeds))!=len(a.seeds):ap.error('种子重复')
    mod=runpy.run_path(str(H/'30_seed11_paths.py'))
    mod['controller']()
    p=json.loads((H/'day15f_prepare.json').read_text());task=Path(p['candidate']).resolve()
    if not (p['ready'] and p['fixed_state_removed'] and task.parent.parent==H and task.parent.name.startswith('day15f_') and task.name=='libero-10-0' and (task/'task.md').is_file()):ap.error('检查 Day 15F 副本')
    print('预检通过，种子',a.seeds)
    if not a.simulate:return
    out=Path(tempfile.mkdtemp(prefix='day18b_',dir=H));rows=[]
    for seed in a.seeds:
        r=dict(seed=seed,scan={},phase='scan',status='ERROR');rows.append(r)
        print('开始 Seed',seed,flush=True)
        try:one(seed,out,task,mod,r)
        except Exception as exc:
            r['error']=type(exc).__name__+' '+str(exc)[:350];traceback.print_exc()
        finally:
            print(seed,r['status'],r.get('evaluation'))
            save(out,rows,a.seeds)
        if r['status']=='ERROR' and not (r['phase']=='scan' and 'steps' not in r['scan']
            and r['error'] in ('ValueError unexpected height or pose','ValueError unexpected start position','ValueError unexpected orientation')):break
if __name__=='__main__':main()
