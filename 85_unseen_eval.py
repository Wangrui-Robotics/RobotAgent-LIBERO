"""Day 31-C: first-attempt evaluation on frozen custom LIBERO layouts. Offline by default."""
from pathlib import Path
import argparse,hashlib,json,math,runpy,zipfile,collections,statistics,fcntl
H=Path(__file__).resolve().parent
ROOT=H/'day31b_48feu6q9'
OUT=H/'day31c_48feu6q9'
MANIFEST='93848a3e0c77595b1f3bba76f91166649373dc5fdefb27cca0b99c215627addc'
BANK='326816a308d76219e204cd5232521cc92112e3df67ec18b638ed50a1df1a3627'
def check(ok,msg):
    if not ok:raise ValueError(msg)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def task(r):return ROOT/f"layout_{r['number']:02d}"/'libero-10-0'
def distance(x,y):
    return max(math.dist(a[:2],b[:2]) for a,b in zip(x,y))*1000
def frozen():
    check(ROOT.is_dir(),'请保留服务器上的原始 day31b_48feu6q9 目录，仅有 ZIP 无法运行')
    f=ROOT/'manifest.json';bank=ROOT/'reference_positions.json'
    check(sha(f)==MANIFEST and sha(bank)==BANK,'冻结清单或预设记录发生变化')
    m=json.loads(f.read_text());refs=json.loads(bank.read_text())['settled']
    rows=m['rows']
    check(m['complete'] and len(rows)==30 and len(refs)==50,'采样未完成')
    seen=[]
    for i,r in enumerate(rows,1):
        folder=task(r)
        check(r['seed']==31000+i and r['number']==i and folder.resolve()==folder,'布局路径或顺序异常')
        check(sha(folder/'task.md')==r['task_sha256'] and (folder/'verifier').exists(),f'布局 {i} 的任务副本不符')
        check(min(distance(r['settled'],x) for x in refs+seen)>=5,'布局过近')
        seen.append(r['settled'])
    return rows
def audit(out,r,layout):
    n=layout['seed'];folder=out/f'seed_{n}'
    file,=folder.glob('robouse_tools_*/result.json')
    ev=json.loads(file.read_text())
    check(ev['seed']==n and ev['task_sha256']==layout['task_sha256'] and ev['accepted'] is True,'SDK 加载的任务或种子不符')
    check(ev['steps']==r['evaluation']['steps']<=520 and ev['task_success'] is (r['outcome']=='PASS'),'评估不一致')
    if r['outcome']=='PASS':
        acts=json.loads((folder/'metrics.json').read_text())['actions']
        check(acts[-1]['ended'] and acts[-1]['native_steps']==ev['steps'] and len(r['trace'])==10
              and all(t['state']=='DONE' for t in r['trace']),'动作或计划记录不符')
    r['sdk_verified']=True
def save(out,rows,versions,plan):
    counts=collections.Counter(r['outcome'] for r in rows)
    good=[r['evaluation']['steps'] for r in rows if r['outcome']=='PASS']
    summary=dict(experiment='fresh_reset_v1_direct',planned=30,completed=len(rows),remaining=30-len(rows),
        model_called=False,source_hashes=versions,counts=counts,rows=rows,
        distinct_images=len({r['view_hash'] for r in rows if r.get('view_hash')}),
        mean_pass_steps=statistics.mean(good) if good else None)
    if len(rows)==30:summary['success_rate']=len(good)/30
    tmp=out/'summary.tmp'
    tmp.write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf8')
    tmp.replace(out/'summary.json')
    tmp=out/'writing.tmp'
    with zipfile.ZipFile(tmp,'w',zipfile.ZIP_DEFLATED) as z:
        z.write(out/'summary.json','summary.json')
        z.write(ROOT/'manifest.json','manifest.json')
        z.writestr('plan.json',json.dumps(plan,ensure_ascii=False,indent=2))
        for r in rows:
            folder=out/f"seed_{r['seed']}"
            pats=['metrics.json','robouse_tools_*/result.json','scan_start.json','initial_state.json','initial/*.png','initial/calibration.json']
            if r['outcome']!='PASS':pats+=['*.png','A/*.png','B/*.png','A/calibration.json','B/calibration.json']
            for pat in pats:
                for f in folder.glob(pat):
                    if f.is_file():z.write(f,f.relative_to(out))
    tmp.replace(out.with_suffix('.zip'))
    print('已记录',len(rows),'/30',dict(counts),'报告',out.with_suffix('.zip'),flush=True)
    if len(rows)==30:print('30 组通过比例',format(len(good)/30,'.1%'),'SDK 已核验',sum(bool(r.get('sdk_verified')) for r in rows))
def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--simulate',action='store_true')
    ap.add_argument('--limit',type=int,default=30,choices=range(1,31))
    a=ap.parse_args()
    layouts=frozen()
    src=H/'77_agent_eval.py'
    check(sha(src)=='d6ac1caf1be6282b4877ed4e59f0ef29be243def12b7803027355c3e637d42af','77 号脚本版本不符')
    m=runpy.run_path(str(src));b,g=m['b'],m['g']
    plan,skills=b['batch']['load'](H/'day24c_seed11_dqe13f4m.zip')
    g['d']['controller']()
    g['policy']['make_trial']({},{})
    versions=dict(b['EXPECTED'],manifest=MANIFEST)
    for f in ['64_cap_recovery.py','65_release_hold.py','67_no_hold_pair.py','69_edge_cap.py',src.name,Path(__file__).name]:
        versions[f]=sha(H/f)
    print('预检通过，30 个任务副本，固定十步计划，高位精调直接释放')
    if not a.simulate:return
    import uni_robot_agent as sdk
    OUT.mkdir(exist_ok=True)
    with (OUT/'run.lock').open('a') as lock:
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise SystemExit('已有进程运行，请勿重复启动')
        rows=[]
        state=OUT/'summary.json'
        if state.exists():
            s=json.loads(state.read_text());rows=s['rows']
            check(s['source_hashes']==versions and [r['seed'] for r in rows]==[t['seed'] for t in layouts[:len(rows)]],'断点版本或顺序不一致')
        save(OUT,rows,versions,plan)
        for layout in layouts[len(rows):len(rows)+a.limit]:
            n=layout['seed'];folder=OUT/f'seed_{n}'
            print('正在执行布局',layout['number'],'/30，Seed',n,flush=True)
            check(sha(task(layout)/'task.md')==layout['task_sha256'],'任务文件变更')
            if folder.exists():
                raise SystemExit('检测到未写入汇总的中断回合。请保留目录并发送终端截图，避免重复计分。')
            r=g['run'](n,OUT,task(layout),skills,sdk)
            r.update(layout=layout['number'],expected_task_sha256=layout['task_sha256'])
            # A failed deployment before simulation is retryable, not a scored trial.
            if not r.get('simulation_started') and not list(folder.glob('robouse_tools_*/result.json')):
                if folder.exists():
                    import tempfile
                    folder.rename(Path(tempfile.mkdtemp(prefix='setup_',dir=OUT))/folder.name)
                raise SystemExit('仿真未启动，请检查部署 '+str(r.get('error')))
            try:
                audit(OUT,r,layout)
                if r.get('view_hash') and any(t.get('view_hash')==r['view_hash'] for t in rows):
                    raise ValueError('不同任务出现重复初始画面，请核查')
            except (OSError,ValueError,TypeError,KeyError,IndexError) as exc:
                r.update(original_outcome=r['outcome'],outcome='REVIEW',sdk_verified=False,audit_error=str(exc))
            rows.append(r)
            print(n,r['outcome'],r.get('error') or r.get('evaluation'),r.get('audit_error',''),flush=True)
            save(OUT,rows,versions,plan)
            if r.get('audit_error'):raise SystemExit('本轮需复核，已暂停。请上传报告。')
if __name__=='__main__':main()
