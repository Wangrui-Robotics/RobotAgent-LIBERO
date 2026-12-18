"""Day 24-A. Replay only. Never run model-generated code or send robot commands."""
import argparse, hashlib, json, math, runpy, tempfile, zipfile
from pathlib import Path
H=Path(__file__).resolve().parent
replay=runpy.run_path(str(H/'52_plan_replay.py'))
ALIASES={'tomato_sauce':'tomato','alphabet_soup':'soup'}

def require(ok,why):
    if not ok: raise ValueError(why)

def read(z,name):
    require(z.namelist().count(name)==1 and z.getinfo(name).file_size<=1000000,'缺失、重复或过大的记录 '+name)
    return json.loads(z.read(name).decode(),object_pairs_hook=replay['api']['RULES']['unique'],
                      parse_constant=replay['api']['reject_constant'])

def load_plan(b,c):
    raw,plan=replay['read_bundle'](b)
    with zipfile.ZipFile(c) as z:
        r=read(z,'report.json')
        require(read(z,'validated_plan.json')==plan,'B/C 计划不一致')
    digest=hashlib.sha256(raw.encode()).hexdigest()
    require(r['reply_sha256']==digest and r['status']=='PASS' and r['source_consistent'] is True,'来源复核失败')
    require(r['passed']==r['total']==len(r['tests'])==20 and all(t['passed'] is True and t['actual']==t['expected'] for t in r['tests']),'自测未通过')
    return plan,digest

def bind(plan):
    why=replay['validate'](plan)
    require(why is None,why)
    skills=[]
    for i,step in enumerate(plan['steps'],1):
        op,subject,*rest=step
        # Only the local table resolves controller hooks. Plan strings never select Python functions.
        group={'locate':'scan.initial','scan':'scan.AB','review':'auto_review','evaluate':'session.result',
               'pick':'execute.close','verify_lift':'execute.lift','place':'execute.release'}[op]
        skills.append(dict(index=i,step=step,hook=group,object_id=ALIASES.get(subject)))
    return skills

def audit(skills,r,m):
    a=m['actions']; g=r['grasp_test']; trace=[]; cursor=-1
    def action(stage,tool,prefix=False):
        nonlocal cursor
        indices=[i for i,x in enumerate(a) if (x['stage'].startswith(stage) if prefix else x['stage']==stage)]
        require(indices and (prefix or len(indices)==1) and min(indices)>cursor,'动作缺失、重复或乱序 '+stage)
        require(all(a[i]['tool']==tool for i in indices),'工具不匹配 '+stage)
        cursor=max(indices)
        return a[cursor]
    for skill in skills:
        op,subject,*_=skill['step']; name=skill['object_id']
        item=dict(skill,state='BLOCKED');trace.append(item)
        try:
            if op=='locate':
                require(r['cans']=='MATCHED' and len(r['lids'])==2 and m['lids']==r.get('retry_lids',r['lids']),'双罐匹配异常')
                for target in ALIASES:
                    require(max(r['targets'][target]['reprojection_errors_px'])<=3,'投影误差过大')
                item['evidence']='双罐定位通过'
            elif op=='scan':
                b=r['basket_candidate']
                require(0<r['scan_end']==r['steps']<=160 and len(r['centers_yx'])==2 and b['point_xyz']==m['basket'],'扫描交接不一致')
                item['evidence']=r['scan_end']
            elif op=='review':
                require(r['auto_review']['passed'] is True,'篮口复核未通过')
                item['evidence']='auto_review.passed'
            elif op=='pick':
                require(not r.get('stopped'),'控制器已停止 '+str(r.get('stopped')))
                if name=='tomato' and g['mode']=='high_empty':
                    require(g['relocalized'] is True and g['retry_count']==1 and r['initial_sid']!=r['recheck_sid']
                            and len(r['retry_lids'])==2 and m['retry_lids']==r['retry_lids']
                            and all(math.dist(u,v)<=.008 for u,v in zip(r['lids'],r['retry_lids'])),'重新定位核验失败')
                    require(action('empty_close','grasp')['opening']<.55,'空合证据不足')
                    require(action('empty_reopen','release')['opening']>.94,'重新张开失败')
                    action('reobserve_','move',True)
                    action('retry_above_','move',True)
                down=action(name+'_down_','move',True)
                x0,y0,z0=m['lids'][int(name=='soup')]
                require(math.dist(down['target'][:3],[x0,y0,z0-.025])<.0001,'下降目标不符')
                x=action(name+'_close','grasp')
                require(.55<=x['opening']<=.91,'闭合异常')
                item['evidence']=x['native_steps']
            elif op=='verify_lift':
                x=action(name+'_lift_','move',True); v=g['lifts'][name]
                require(v['passed'] is True and .55<=v['lifted']<=.91 and v['delta']>=20
                        and abs(v['closed']-v['lifted'])<=.09 and v['lifted']==x['opening'],'提升证据不足')
                item['evidence']=x['native_steps']
            elif op=='place':
                action(name+'_carry_','move',True)
                dx,dy,dz=m[name+'_release_check']['offset_mm']
                require(math.hypot(dx,dy)<=10 and abs(dz)<=10,'投放位置异常')
                x=action(name+'_release','release')
                item['evidence']=x['native_steps']
            elif op=='evaluate':
                ev=r['evaluation'];last=a[-1]
                require(last['stage'] in ('soup_release','soup_settle') and last['ended'] is True and last['reason']=='native_end','缺少终止证据')
                require(ev['accepted'] is True and ev['task_success'] is True and ev['failure_category'] is None
                        and r['status']=='PASS' and r['experiment_passed'] is True and not r.get('error'),'历史评估未通过')
                ticks=[r['scan_end']]+[x['native_steps'] for x in a]
                require(all(type(t) is int for t in ticks) and all(i<j for i,j in zip(ticks,ticks[1:]))
                        and ticks[-1]==r['last_step']==ev['steps']<=520,'步数异常')
                item['evidence']=ev['steps']
            item['state']='MATCH'
        except (KeyError,IndexError,TypeError,ValueError) as e:
            item['reason']=str(e)
            break
    return trace

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('source',type=Path)
    ap.add_argument('validated',type=Path)
    ap.add_argument('history',type=Path,nargs='+')
    args=ap.parse_args()
    plan,digest=load_plan(args.source,args.validated)
    skills=bind(plan)
    out=Path(tempfile.mkdtemp(prefix='day24a_',dir=H))
    results=[]
    for f in args.history:
        with zipfile.ZipFile(f) as z:
            r,m=read(z,'report.json'),read(z,'metrics.json')
        trace=audit(skills,r,m)
        count=sum(x['state']=='MATCH' for x in trace)
        print(f.name,count,'/ 10',trace[-1].get('reason','历史证据匹配'))
        results.append(dict(source=f.name,seed=r['seed'],mode=r['grasp_test']['mode'],matched=count,trace=trace))
    report=dict(execution=False,model_called=False,reply_sha256=digest,runs=results)
    with zipfile.ZipFile(out.with_suffix('.zip'),'w',zipfile.ZIP_DEFLATED) as z:
        for name,obj in [('bindings.json',skills),('report.json',report)]:
            p=out/name
            p.write_text(json.dumps(obj,ensure_ascii=False,indent=2),encoding='utf8')
            z.write(p,name)
    print('离线报告',out.with_suffix('.zip'))

if __name__=='__main__':main()
