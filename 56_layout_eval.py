"""Day 25-A. Fixed Day 24-C plan, five custom LIBERO layouts. Offline unless --simulate."""
import argparse, hashlib, json, runpy, tempfile, zipfile
from pathlib import Path
H=Path(__file__).resolve().parent
base=runpy.run_path(str(H/'55_text_to_sim.py'))
sim=base['sim']
check=base['require']
read=base['binding']['read']
SEEDS=(20,21,22,23,24)
DIGEST='4f9e9c4f2660abd09d6af278f975111692c901851903ffcfd994bb917dea0bcb'

def load(path):
    with zipfile.ZipFile(path) as z:
        r=read(z,'report.json')
        check(z.namelist().count('reply.txt')==1 and z.getinfo('reply.txt').file_size<=32768,'缺失或重复的原始回复')
        raw=z.read('reply.txt')
        check(hashlib.sha256(raw).hexdigest()==r['reply_sha256']==DIGEST,'本轮固定计划摘要不符')
        plan,skills=base['parse_plan'](raw.decode(),r['task'])
        check(plan==read(z,'plan.json') and r['experiment_passed'] is True and r['evaluation']['task_success'] is True,'基线不符')
        check([x['step'] for x in r['trace'] if x['state']=='DONE']==plan['steps'],'基线执行顺序异常')
    return plan,skills

def run_one(seed,out,path,skills,sdk):
    d=out/f'seed_{seed}'
    d.mkdir()
    log=dict(mode='clean',lifts={})
    r=dict(seed=seed,grasp_test=log,status='INCOMPLETE',experiment_passed=False,simulation_started=False)
    flow=sim['Flow'](skills,r)
    phase='setup'
    try:
        ns=sim['controller']()
        ns.update(_row=r,_log=log,_evidence=sim['evidence'],_flow=flow)
        cfg=sdk.DeploymentConfig(integration='robouse',task='libero-10-0',task_dir=path,
                                 runtime_profile='libero',seed=seed,deploy_gpu=0)
        with sdk.deploy(cfg) as env:
            with sdk.Session(sdk.SessionConfig(integration='robouse',env_url=env.url,no_sam3=True,output_dir=str(d))) as s:
                r['simulation_started']=True
                phase='trial'
                try: sim['trial'](s,d,r,ns)
                finally: s.finish()
        phase='evaluation'
        base['finalize'](d,r,flow,log)
    except Exception as e:
        r['error']=phase+' '+type(e).__name__+' '+str(e)[:300]
        r['status']='ERROR'
        files=list(d.glob('robouse_tools_*/result.json'))
        if len(files)==1:
            try:
                ev=json.loads(files[0].read_text())
                r['evaluation']={k:ev.get(k) for k in ('steps','accepted','task_success','failure_category','stop_reason')}
            except (OSError,ValueError,AttributeError): pass
    for t in r['trace']:
        if t['state']=='RUNNING':t['state']='BLOCKED'
    r['outcome']=('ERROR' if r.get('error') else 'STOP' if r.get('stopped')
                  else 'PASS' if r['experiment_passed'] else 'FAIL' if r['status']=='FAIL' else 'REVIEW')
    pair=[d/'initial'/f'{c}.png' for c in ('agentview','robot0_eye_in_hand')]
    if all(f.is_file() for f in pair):
        r['view_hash']=hashlib.sha256(b''.join(f.read_bytes() for f in pair)).hexdigest()
    return r

def save(out,plan,rows):
    counts={k:sum(r['outcome']==k for r in rows) for k in ('PASS','STOP','FAIL','REVIEW','ERROR')}
    summary=dict(seeds=SEEDS,completed=len(rows),remaining=len(SEEDS)-len(rows),counts=counts,
                 model_called=False,reply_sha256=DIGEST,distinct_initial_pairs=len({r['view_hash'] for r in rows if 'view_hash' in r}),
                 rows=rows)
    if len(rows)==len(SEEDS):summary['success_rate']=counts['PASS']/len(SEEDS)
    tmp=out/'writing.tmp'
    with zipfile.ZipFile(tmp,'w',zipfile.ZIP_DEFLATED) as z:
        for name,data in [('summary.json',summary),('plan.json',plan)]:
            f=out/name
            f.write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf8')
            z.write(f,name)
        for r in rows:
            d=out/f"seed_{r['seed']}"
            for pattern in ('metrics.json','initial_state.json','*.png','initial/*.png','A/*.png','B/*.png','*/calibration.json'):
                for f in d.glob(pattern):
                    if f.is_file():z.write(f,f.relative_to(out))
    tmp.replace(out.with_suffix('.zip'))
    print('已统计',len(rows),'计划',len(SEEDS),counts,'报告包',out.with_suffix('.zip'),flush=True)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source',type=Path,default=H/'day24c_seed11_dqe13f4m.zip')
    ap.add_argument('--simulate',action='store_true')
    a=ap.parse_args()
    plan,skills=load(a.source)
    sim['controller']()
    print('固定计划与控制器预检通过，种子',SEEDS)
    if not a.simulate:
        print('未请求模型或启动仿真')
        return
    cfg=json.loads((H/'day15f_prepare.json').read_text())
    path=Path(cfg['candidate']).resolve()
    check(cfg['ready'] and cfg['fixed_state_removed'] and path.parent.parent==H and path.parent.name.startswith('day15f_')
          and path.name=='libero-10-0' and (path/'task.md').is_file(),'任务副本异常')
    import uni_robot_agent as sdk
    out=Path(tempfile.mkdtemp(prefix='day25a_',dir=H))
    rows=[]
    for seed in SEEDS:
        print('开始 Seed',seed,flush=True)
        r=run_one(seed,out,path,skills,sdk)
        rows.append(r)
        print(seed,r['outcome'],r.get('error') or r.get('stopped') or r.get('evaluation'))
        save(out,plan,rows)
    print('完整通过',sum(r['outcome']=='PASS' for r in rows),'/',len(SEEDS))
if __name__=='__main__':main()
