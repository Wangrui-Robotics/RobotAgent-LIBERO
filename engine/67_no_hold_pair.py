"""Day 26-E. Paired custom LIBERO seeds 40-49, direct release after alignment. Offline by default."""
import argparse, hashlib, json, runpy, tempfile, zipfile, math
from pathlib import Path
H=Path(__file__).resolve().parent
src=H/'65_release_hold.py'
if hashlib.sha256(src.read_bytes()).hexdigest()!='508ab89fa6becccce70d90b4098a2b3f0f39e2f88c426fd96a2d3492626034f4':
    raise SystemExit('请核对 65_release_hold.py 版本')
c=runpy.run_path(str(src))
b,batch,check,run,controller=[c[k] for k in ('b','batch','check','run','controller')]
SEEDS=tuple(range(40,50))

def instrument(code):
    code=b['g']['instrument'](code)
    anchor='        dx,dy,dz=[1000*'
    check(code.count(anchor)==1,'投放位置检查不匹配')
    return code.replace(anchor,"""        if name=='soup':
            if LIMIT-n<24: raise RuntimeError('释放余量不足')
            photo('soup_before_hold_wrist',CAMS[1])
"""+anchor)

controller=b['clone'](b['sim']['controller'],instrument=instrument)
run=b['clone'](b['run'],sim=dict(b['sim'],controller=controller))

def reference(path,plan):
    refs={}
    with zipfile.ZipFile(path) as z:
        s=json.loads(z.read('summary.json'))
        check(json.loads(z.read('plan.json'))==plan and s['experiment']=='holdout_cap_align_hold_6'
              and [r['seed'] for r in s['rows']]==list(SEEDS),'基线不匹配')
        for name in list(b['EXPECTED'])+['64_cap_recovery.py','65_release_hold.py','66_fixed_holdout.py']:
            check(s['source_hashes'][name]==b['digest'](H/name),'版本不一致 '+name)
        for r in s['rows']:
            n=r['seed']
            p=f'seed_{n}/'
            h=hashlib.sha256(b''.join(z.read(p+'initial/'+k+'.png') for k in ('agentview','robot0_eye_in_hand'))).hexdigest()
            acts=json.loads(z.read(p+'metrics.json'))['actions']
            i,=[j for j,t in enumerate(acts) if t['stage']=='soup_pre_hold']
            check(h==r['view_hash'] and acts[i]['steps']==6 and acts[i-1]['stage'].startswith('soup_align_')
                  and r['evaluation']['task_success'] is True and r['outcome']=='PASS','基线异常 '+str(n))
            refs[n]=(h,acts[:i],r['evaluation']['steps'],r['hold_check']['after_xy_error_mm'])
    return refs

def compare(out,r,ref):
    h,prefix,steps,xy=ref
    m=out/f"seed_{r['seed']}"/'metrics.json'
    acts=json.loads(m.read_text())['actions'] if m.exists() else []
    i=len(prefix)
    same=r.get('view_hash')==h
    equal=acts[:i]==prefix
    direct=len(acts)>i and acts[i]['stage']=='soup_release' and not any(t['stage']=='soup_pre_hold' for t in acts)
    ev=r.get('evaluation') or {}
    valid=same and equal and direct and ev.get('accepted') is True and r['outcome'] in ('PASS','FAIL')
    r['alignment']=b['alignment'](out,r['seed'])
    r['comparison']=dict(same_initial=same,same_prefix=equal,direct_release=direct,paired=valid,
                         baseline_steps=steps,baseline_xy_mm=xy,step_delta=ev['steps']-steps if valid else None)
    print('对照',r['comparison'])

def save(out,plan,rows,versions):
    counts={k:sum(r['outcome']==k for r in rows) for k in ('PASS','STOP','FAIL','ERROR','REVIEW')}
    good=[r['evaluation']['steps'] for r in rows if r['outcome']=='PASS']
    summary=dict(experiment='paired_direct_release',seeds=SEEDS,completed=len(rows),remaining=len(SEEDS)-len(rows),counts=counts,
                 model_called=False,reply_sha256=batch['DIGEST'],source_hashes=versions,
                 distinct_initial_pairs=len({r['view_hash'] for r in rows if 'view_hash' in r}),
                 mean_pass_steps=sum(good)/len(good) if good else None,
                 fallback_count=sum(r['live_detector'].get('fallback') is True for r in rows),
                 lift_count=sum('lift_steps' in r['pose_recovery'] for r in rows),rows=rows)
    if [r['seed'] for r in rows]==list(SEEDS):summary['success_rate']=len(good)/len(SEEDS)
    summary['paired_seeds']=[r['seed'] for r in rows if r.get('comparison',{}).get('paired')]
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
    if 'success_rate' in summary:print('对照组通过率',format(summary['success_rate'],'.1%'))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source',type=Path,default=H/'day24c_seed11_dqe13f4m.zip')
    ap.add_argument('--simulate',action='store_true')
    ap.add_argument('--archive',type=Path,default=H/'day26d_ncjo1ipm.zip')
    a=ap.parse_args()
    plan,skills=batch['load'](a.source)
    refs=reference(a.archive,plan)
    controller()
    b['policy']['make_trial']({},{})
    print('预检通过，固定种子',SEEDS,'高位精调后直接释放')
    if not a.simulate:return
    cfg=json.loads((H/'day15f_prepare.json').read_text())
    task=Path(cfg['candidate']).resolve()
    check(cfg['ready'] and cfg['fixed_state_removed'] and task.parent.parent==H
          and task.parent.name.startswith('day15f_') and task.name=='libero-10-0'
          and (task/'task.md').is_file(),'任务副本异常')
    import uni_robot_agent as sdk
    out=Path(tempfile.mkdtemp(prefix='day26e_',dir=H))
    versions=dict(b['EXPECTED'])
    for path in [H/'64_cap_recovery.py',src,Path(__file__)]:versions[path.name]=b['digest'](path)
    rows=[]
    for seed in SEEDS:
        print('开始 Seed',seed,flush=True)
        r=run(seed,out,task,skills,sdk)
        try:compare(out,r,refs[seed])
        except (OSError,ValueError,KeyError,TypeError) as exc:r['metrics_warning']=str(exc)
        rows.append(r)
        print(seed,r['outcome'],r.get('evaluation'),r.get('error'))
        save(out,plan,rows,versions)
if __name__=='__main__':main()
