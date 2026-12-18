"""Day 25-G. Paired custom LIBERO simulation retest, high precision alignment on seeds 25-29."""
import math, argparse, hashlib, json, runpy, tempfile, zipfile
from pathlib import Path
H=Path(__file__).resolve().parent
policy=runpy.run_path(str(H/'59_gripper_check.py'))
batch=policy['batch']
sim=policy['sim']
SEEDS=(25,26,27,28,29)

clone=policy['clone']
original=sim['controller'].__globals__['instrument']

def instrument(code):
    anchor="        dx,dy,dz=[1000*"
    batch['check'](code.count(anchor)==1,'控制器版本不符')
    align="""        if name=='soup':
            if LIMIT-n<42: raise RuntimeError('精调前步数余量不足')
            report['soup_carry_target']=drop+[high]
            release_z=high
            report['soup_drop']=drop+[release_z]
            flush()
            go(name+'_align',drop+[release_z],.004,True)
            if LIMIT-n<18: raise RuntimeError('释放前步数余量不足')
"""
    return original(code.replace(anchor,align+anchor))

sim=dict(sim,controller=clone(sim['controller'],instrument=instrument))

def reference(path,plan,versions):
    check=batch['check']
    with zipfile.ZipFile(path) as z:
        a=json.loads(z.read('summary.json'))
        check(json.loads(z.read('plan.json'))==plan,'基线计划不同')
        check(a['reply_sha256']==batch['DIGEST'],'计划摘要不同')
        check([r['seed'] for r in a['rows']]==list(SEEDS),'基线种子不完整')
        for k,v in a['source_hashes'].items():
            check(versions.get(k)==v,'基线脚本版本不同 '+k)
        ref={}
        for r in a['rows']:
            seed=r['seed']
            prefix=f'seed_{seed}/'
            h=hashlib.sha256(b''.join(z.read(prefix+'initial/'+c+'.png') for c in ('agentview','robot0_eye_in_hand'))).hexdigest()
            ev=r['evaluation']
            check(h==r['view_hash'] and ev['accepted'] is True and
                  r['outcome']==('PASS' if ev['task_success'] else 'FAIL'),'基线异常 '+str(seed))
            m=json.loads(z.read(prefix+'metrics.json'))
            ref[seed]=dict(view_hash=h,outcome=r['outcome'],steps=ev['steps'],
                           height_mm=m['soup_release_check']['height_above_rim_mm'],
                           xy_mm=math.hypot(*m['soup_release_check']['offset_mm'][:2]))
    return ref

def compare(out,r,base):
    path=out/f"seed_{r['seed']}"/'metrics.json'
    m={}
    if path.is_file():
        try: m=json.loads(path.read_text())
        except (OSError,ValueError): pass
    same=base['view_hash']==r.get('view_hash')
    align=any(x['stage'].startswith('soup_align_') for x in m.get('actions',[]))
    height=m.get('soup_release_check',{}).get('height_above_rim_mm')
    offset=m.get('soup_release_check',{}).get('offset_mm')
    xy=math.hypot(*offset[:2]) if offset else None
    paired=same and align and height is not None and r['outcome'] in ('PASS','FAIL')
    r['comparison']=dict(baseline=base,same_initial=same,align_seen=align,height_mm=height,xy_mm=xy,paired=paired)
    print('初始图一致',same,'执行精调',align,'释放前高度 mm',base['height_mm'],'->',height,
          '结果',base['outcome'],'->',r['outcome'],'可配对',paired)

def run(seed,out,task,skills,sdk):
    live,pose={},{}
    trial=policy['make_trial'](live,pose)
    one=policy['clone'](batch['run_one'],sim=dict(sim,trial=trial))
    r=one(seed,out,task,skills,sdk)
    r.update(live_detector=live,pose_recovery=pose)
    return r

def save(out,plan,rows,versions):
    counts={k:sum(r['outcome']==k for r in rows) for k in ('PASS','STOP','FAIL','ERROR','REVIEW')}
    good=[r['evaluation']['steps'] for r in rows if r['outcome']=='PASS']
    summary=dict(seeds=SEEDS,completed=len(rows),remaining=len(SEEDS)-len(rows),counts=counts,
                 model_called=False,reply_sha256=batch['DIGEST'],source_hashes=versions,
                 distinct_initial_pairs=len({r['view_hash'] for r in rows if 'view_hash' in r}),
                 mean_pass_steps=sum(good)/len(good) if good else None,
                 fallback_count=sum(r['live_detector'].get('fallback') is True for r in rows),
                 lift_count=sum('lift_steps' in r['pose_recovery'] for r in rows),rows=rows)
    if [r['seed'] for r in rows]==list(SEEDS):summary['success_rate']=len(good)/len(SEEDS)
    summary['experiment']='paired_retest_soup_align_high_4mm'
    summary['paired_seeds']=[r['seed'] for r in rows if r['comparison']['paired']]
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
    if 'success_rate' in summary:print('复测通过率',format(summary['success_rate'],'.1%'))

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source',type=Path,default=H/'day24c_seed11_dqe13f4m.zip')
    ap.add_argument('--simulate',action='store_true')
    ap.add_argument('--archive',type=Path,default=H/'day25e_zvv356ik.zip')
    ap.add_argument('--lowered',type=Path,default=H/'day25f_ftfqnyh4.zip')
    a=ap.parse_args()
    plan,skills=batch['load'](a.source)
    sim['controller']()
    policy['make_trial']({},{})
    versions={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in H.glob('*.py')
              if p.name[:3] in ('54_','55_','56_','57_','59_','60_','61_','62_')}
    ref=reference(a.archive,plan,versions)
    lowered=reference(a.lowered,plan,versions)
    for seed in SEEDS:
        batch['check'](ref[seed]['view_hash']==lowered[seed]['view_hash'] and
                       85<=lowered[seed]['height_mm']<=105 and 113<=ref[seed]['height_mm']<=133,
                       '请检查两份对照报告 '+str(seed))
    print('下降组结果',{k:v['outcome'] for k,v in lowered.items()})
    print('原始结果',{k:v['outcome'] for k,v in ref.items()})
    print('离线预检通过，固定计划，种子',SEEDS)
    if not a.simulate:return
    cfg=json.loads((H/'day15f_prepare.json').read_text())
    task=Path(cfg['candidate']).resolve()
    batch['check'](cfg['ready'] and cfg['fixed_state_removed'] and task.parent.parent==H
                   and task.parent.name.startswith('day15f_') and task.name=='libero-10-0'
                   and (task/'task.md').is_file(),'任务副本异常')
    import uni_robot_agent as sdk
    out=Path(tempfile.mkdtemp(prefix='day25g_',dir=H))
    rows=[]
    for seed in SEEDS:
        print('开始 Seed',seed,flush=True)
        r=run(seed,out,task,skills,sdk)
        compare(out,r,ref[seed])
        r['comparison']['lowered']=lowered[seed]
        print('E/F/G 水平误差 mm',ref[seed]['xy_mm'],lowered[seed]['xy_mm'],r['comparison']['xy_mm'])
        rows.append(r)
        print(seed,r['outcome'],r.get('error') or r.get('stopped') or r.get('evaluation'))
        save(out,plan,rows,versions)
if __name__=='__main__':main()
