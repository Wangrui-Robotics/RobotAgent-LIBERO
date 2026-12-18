"""Day 29. Frozen direct-release policy, custom LIBERO simulation. Default: offline."""
import argparse,hashlib,json,runpy,tempfile,zipfile,statistics
from pathlib import Path
H=Path(__file__).resolve().parent
SEEDS=list(range(70,100))
src=H/'69_edge_cap.py'
def digest(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def check(ok,msg):
    if not ok:raise ValueError(msg)
check(digest(src)=='a0fd982d8a9b37a522d51df13d3a89bba0e0a1513a331d27d731e7675ff3c402','请检查修复后的 69_edge_cap.py')
g=runpy.run_path(str(src))
b=g['b']
def audit(path,plan):
    with zipfile.ZipFile(path) as z:
        s=json.loads(z.read('summary.json'))
        check(json.loads(z.read('plan.json'))==plan,'计划不同')
        for f,h in s['source_hashes'].items():
            if f in ('76_release_pair.py','75_lower_regression.py'):continue
            check(Path(f).name==f and f.endswith('.py') and digest(H/f)==h,'依赖版本不同 '+f)
        for k in ['direct','lower']:
            rs=s['rows'][k]
            check([r['seed'] for r in rs]==list(range(60,70)),'Day 28-B 记录不全')
            for r in rs:
                prefix=f"{k}/seed_{r['seed']}/robouse_tools_"
                f,=[f for f in z.namelist() if f.startswith(prefix) and f.endswith('/result.json')]
                ev=json.loads(z.read(f))
                check(ev['seed']==r['seed'] and ev['accepted'] is True and ev['task_success'] is (r['outcome']=='PASS') and ev['steps']==r['evaluation']['steps'],'SDK 结果不一致')
            print(k,sum(r['outcome']=='PASS' for r in rs),'/10 平均步数',statistics.mean(r['evaluation']['steps'] for r in rs))
def save(out,plan,rows,versions):
    good=[r for r in rows if r['outcome']=='PASS']
    counts={k:sum(r['outcome']==k for r in rows) for k in ['PASS','FAIL','ERROR','STOP','REVIEW','INTERRUPTED']}
    s=dict(experiment='direct_fixed_70_99',model_called=False,seeds=SEEDS,completed=len(rows),remaining=30-len(rows),
           source_hashes=versions,counts=counts,rows=rows,distinct_images=len({r['view_hash'] for r in rows if r.get('view_hash')}),
           mean_pass_steps=statistics.mean(r['evaluation']['steps'] for r in good) if good else None)
    if len(rows)==30:s['success_rate']=len(good)/30
    tmp=out/'summary.tmp'
    tmp.write_text(json.dumps(s,ensure_ascii=False,indent=2),encoding='utf8')
    tmp.replace(out/'summary.json')
    tmp=out/'writing.tmp'
    with zipfile.ZipFile(tmp,'w',zipfile.ZIP_DEFLATED) as z:
        z.write(out/'summary.json','summary.json')
        z.writestr('plan.json',json.dumps(plan,ensure_ascii=False,indent=2))
        for r in rows:
            folder=out/f"seed_{r['seed']}"
            for pat in ['metrics.json','robouse_tools_*/result.json','scan_start.json','initial_state.json','initial/*.png','initial/calibration.json','*.png','A/*.png','B/*.png','A/calibration.json','B/calibration.json']:
                for f in folder.glob(pat):
                    if f.is_file():z.write(f,f.relative_to(out))
    tmp.replace(out.with_suffix('.zip'))
    print('已完成',len(rows),'/30',counts,'报告',out.with_suffix('.zip'),flush=True)
    if 'success_rate' in s:print('完整首次通过率',format(s['success_rate'],'.1%'))
def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source',type=Path,default=H/'day24c_seed11_dqe13f4m.zip')
    ap.add_argument('--archive',type=Path,default=H/'day28b_u27t_o_q.zip')
    ap.add_argument('--simulate',action='store_true')
    ap.add_argument('--resume',type=Path,help='已有 day29a_ 目录')
    ap.add_argument('--limit',type=int,default=30,choices=range(1,31))
    args=ap.parse_args()
    plan,skills=b['batch']['load'](args.source)
    audit(args.archive,plan)
    g['d']['controller']()
    g['policy']['make_trial']({},{})
    print('预检通过，沿用固定计划，边缘罐盖恢复 + 高位精调直接释放，Seed 70–99')
    if not args.simulate:return
    cfg=json.loads((H/'day15f_prepare.json').read_text())
    task=Path(cfg['candidate']).resolve()
    check(cfg['ready'] and cfg['fixed_state_removed'] and task.parent.parent==H and task.parent.name.startswith('day15f_') and task.name=='libero-10-0' and (task/'task.md').is_file(),'任务副本异常')
    import uni_robot_agent as sdk
    versions=dict(b['EXPECTED'])
    for f in ['64_cap_recovery.py','65_release_hold.py','67_no_hold_pair.py',src.name,Path(__file__).name]:
        versions[f]=digest(H/f)
    versions['task.md']=digest(task/'task.md')
    rows=[]
    if args.resume:
        out=args.resume.resolve()
        check(out.is_dir() and out.parent==H and out.name.startswith('day29a_'),'请指定原目录')
        s=json.loads((out/'summary.json').read_text())
        rows=s['rows']
        check(s['source_hashes']==versions and s['seeds']==SEEDS and [r['seed'] for r in rows]==SEEDS[:len(rows)],'版本或记录不一致')
    else:out=Path(tempfile.mkdtemp(prefix='day29a_',dir=H))
    print('本批目录',out,flush=True)
    save(out,plan,rows,versions)
    for n in SEEDS[len(rows):len(rows)+args.limit]:
        folder=out/f'seed_{n}'
        if folder.exists():
            r=dict(seed=n,outcome='INTERRUPTED',error='上次中断，保留原记录，不重跑')
        else:
            print('开始 Seed',n,flush=True)
            r=g['run'](n,out,task,skills,sdk)
            try:r['alignment']=b['alignment'](out,n)
            except (OSError,ValueError,TypeError,KeyError) as exc:r['metrics_warning']=str(exc)
        print(n,r['outcome'],r.get('error') or r.get('evaluation'))
        rows.append(r)
        save(out,plan,rows,versions)
if __name__=='__main__':main()
