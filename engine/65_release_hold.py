"""Day 26-C. Single custom LIBERO seed 30, hold before soup release. Offline by default."""
import argparse, hashlib, json, runpy, tempfile, zipfile, math
from pathlib import Path
H=Path(__file__).resolve().parent
src=H/'64_cap_recovery.py'
if hashlib.sha256(src.read_bytes()).hexdigest()!='ff5d0b267258319ea15715a71116b74c66f595b883199c012f3a50345f08f82f':
    raise SystemExit('请核对 64_cap_recovery.py 版本')
b=runpy.run_path(str(src))
clone,sim,batch=b['clone'],b['sim'],b['batch']
check=batch['check']

def instrument(code):
    code=b['g']['instrument'](code)
    anchor='        dx,dy,dz=[1000*'
    check(code.count(anchor)==1,'投放检查位置不匹配')
    addition="""        if name=='soup':
            if LIMIT-n<24: raise RuntimeError('保持和释放余量不足')
            start=list(p[:3])
            start_n=n
            photo('soup_before_hold_wrist',CAMS[1])
            feedback=act('soup_pre_hold','hold',dict(steps=6))
            report['hold_check']=dict(before=start,after=list(p[:3]),steps=n-start_n,
                horizontal_mm=1000*math.dist(start[:2],p[:2]),opening=width)
            flush()
            print('松爪前保持',report['hold_check'])
            if n-start_n!=6 or feedback['reason']!='requested_step_budget':
                raise RuntimeError('保持动作反馈异常')
"""
    return code.replace(anchor,addition+anchor)

controller=clone(sim['controller'],instrument=instrument)
run=clone(b['run'],sim=dict(sim,controller=controller))
SEEDS=(30,)
def save(out,plan,rows,versions):
    counts={k:sum(r['outcome']==k for r in rows) for k in ('PASS','STOP','FAIL','ERROR','REVIEW')}
    good=[r['evaluation']['steps'] for r in rows if r['outcome']=='PASS']
    summary=dict(experiment='soup_hold_6',seeds=SEEDS,completed=len(rows),remaining=len(SEEDS)-len(rows),counts=counts,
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
    if 'success_rate' in summary:print('单组补测通过率',format(summary['success_rate'],'.1%'))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source',type=Path,default=H/'day24c_seed11_dqe13f4m.zip')
    ap.add_argument('--archive',type=Path,default=H/'day26a_fycf136y.zip')
    ap.add_argument('--simulate',action='store_true')
    a=ap.parse_args()
    plan,skills=batch['load'](a.source)
    controller()
    b['policy']['make_trial']({},{})
    with zipfile.ZipFile(a.archive) as z:
        check(json.loads(z.read('plan.json'))==plan,'计划不匹配')
        ref,=[r for r in json.loads(z.read('summary.json'))['rows'] if r['seed']==30]
        acts=json.loads(z.read('seed_30/metrics.json'))['actions']
        check(ref['outcome']=='FAIL' and acts[-3]['stage']=='soup_align_1' and acts[-2]['stage']=='soup_release','基线异常')
        print('原释放阶段水平位移 mm',round(math.dist(acts[-3]['pose'][:2],acts[-2]['pose'][:2])*1000,2))
    print('预检通过，Seed 30，汤罐释放前保持 6 步')
    if not a.simulate:return
    cfg=json.loads((H/'day15f_prepare.json').read_text())
    task=Path(cfg['candidate']).resolve()
    check(cfg['ready'] and cfg['fixed_state_removed'] and task.parent.parent==H
          and task.parent.name.startswith('day15f_') and task.name=='libero-10-0'
          and (task/'task.md').is_file(),'任务副本异常')
    import uni_robot_agent as sdk
    out=Path(tempfile.mkdtemp(prefix='day26c_',dir=H))
    r=run(30,out,task,skills,sdk)
    r['same_initial']=r.get('view_hash')==ref['view_hash']
    r['alignment']=b['alignment'](out,30)
    f=out/'seed_30'/'metrics.json'
    if f.exists():
        m=json.loads(f.read_text())
        actions=m['actions']
        r['hold_check']=m.get('hold_check')
        r['matched_prefix']=actions[:len(acts)-2]==acts[:-2]
    print('Seed 30',r['outcome'],r.get('evaluation'),r.get('error'),'初始图一致',r['same_initial'],'保持前动作一致',r.get('matched_prefix'))
    versions=dict(b['EXPECTED'])
    for path in [src,Path(__file__)]:versions[path.name]=b['digest'](path)
    save(out,plan,[r],versions)
if __name__=='__main__':main()
