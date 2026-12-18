"""Day 24-C: one text planning request, strict validation, Seed 11 LIBERO only.
Offline by default. Requires the Day 23 and 24 scripts in this directory."""
import argparse, getpass, hashlib, json, runpy, tempfile, types, warnings, zipfile
from pathlib import Path
H=Path(__file__).resolve().parent
sim=runpy.run_path(str(H/'54_plan_sim.py'))
binding=sim['binding']
api=binding['replay']['api']
goal=api['GOAL']
phrases=(goal,'先把番茄酱罐放进篮子，再放入字母汤罐','请依次把番茄酱罐、字母汤罐放入篮筐')

def require(test,message):
    if not test:raise ValueError(message)

def parse_plan(text,task):
    require(task in phrases,'未支持的指令')
    obj=api['parse'](text)
    require(isinstance(obj,dict) and obj.get('goal')==task,'模型未原样返回任务')
    # Only normalize the verified wording. No step is repaired or substituted.
    plan=dict(obj,goal=goal)
    skills=binding['bind'](plan)
    return plan,skills

def plan_once(task,meta):
    prompt=api['PROMPT']
    require(prompt.endswith(goal),'规划模板版本不匹配')
    fn=api['request']
    request=types.FunctionType(fn.__code__,dict(fn.__globals__,PROMPT=prompt[:-len(goal)]+task))
    print('发送任务与技能规则至北京百炼',api['MODEL'],'仅一次，可能计费。通过检查后自动启动 Seed 11 仿真。')
    if input('输入 RUN 继续，其他输入取消 > ').strip()!='RUN':raise SystemExit('已取消')
    with warnings.catch_warnings():
        warnings.simplefilter('error',getpass.GetPassWarning)
        key=getpass.getpass('北京 API Key（不回显）> ').strip()
    if not (key.startswith('sk-') and key.isascii() and key.isprintable() and ' ' not in key):
        raise SystemExit('密钥格式异常，未发送')
    try:
        text=request(key,meta)
    except Exception as exc:
        raise RuntimeError('请求失败，无自动重试 '+type(exc).__name__) from None
    require(meta.get('returned_model')==api['MODEL'] and meta.get('finish_reason')=='stop','模型或结束标志异常')
    return text

def finalize(out,row,flow,log):
    results=list(out.glob('robouse_tools_*/result.json'))
    require(len(results)==1,'缺少唯一的官方结果')
    ev=json.loads(results[0].read_text())
    row['evaluation']={k:ev.get(k) for k in ('accepted','task_success','failure_category','steps','stop_reason')}
    f=out/'metrics.json'
    m=json.loads(f.read_text()) if f.exists() else {}
    row['status']=sim['audit'](row,m)
    ok=(row['status']=='PASS' and not row.get('error') and len(flow.trace)==10
        and flow.trace[-1]['state']=='RUNNING' and flow.trace[-1]['step']==['evaluate','task']
        and all(t['state']=='DONE' for t in flow.trace[:-1])
        and all(log['lifts'].get(k,{}).get('passed') is True for k in ('tomato','soup'))
        and [a['stage'] for a in m.get('actions',[]) if a['tool']=='grasp']==['tomato_close','soup_close'])
    if ok:flow.done(ev['steps'])
    row['experiment_passed']=ok
    if not ok and row['status']=='PASS': row['status']='REVIEW'

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--task',default=phrases[1],help='支持的指令见 --list')
    ap.add_argument('--list',action='store_true')
    ap.add_argument('--send',action='store_true')
    ap.add_argument('--simulate',action='store_true')
    a=ap.parse_args()
    if a.list:
        print(*phrases,sep='\n')
        return 0
    if a.send!=a.simulate:ap.error('本实验须同时指定 --send 和 --simulate，或均不指定进行离线检查')
    task=a.task.strip().rstrip('。')
    if task not in phrases:ap.error('仅支持固定双罐任务，请用 --list 查看；未发出请求')
    ns=sim['controller']()
    print('任务',task)
    if not a.send:
        example=dict(api['RULES']['DEMO'],goal=task)
        _,skills=parse_plan(json.dumps(example),task)
        print('本地样例预检通过',len(skills),'步，未请求模型或启动仿真')
        return 0
    cfg=json.loads((H/'day15f_prepare.json').read_text())
    path=Path(cfg['candidate']).resolve()
    require(cfg['ready'] and cfg['fixed_state_removed'] and path.parent.parent==H and path.parent.name.startswith('day15f_')
            and path.name=='libero-10-0' and (path/'task.md').is_file(),'任务副本异常，未发送')
    from uni_robot_agent import DeploymentConfig,Session,SessionConfig,deploy
    deployment=DeploymentConfig(integration='robouse',task='libero-10-0',task_dir=path,
                                runtime_profile='libero',seed=11,deploy_gpu=0)
    out=Path(tempfile.mkdtemp(prefix='day24c_seed11_',dir=H))
    meta={'model':api['MODEL'],'request_attempted':False}
    log=dict(mode='clean',lifts={})
    row=dict(seed=11,task=task,model_request=meta,grasp_test=log,trace=[],status='INCOMPLETE',
             simulation_started=False,experiment_passed=False)
    phase='request'
    try:
        raw=plan_once(task,meta)
        phase='validation'
        require(isinstance(raw,str) and len(raw.encode())<=32768,'回复缺失或过长')
        row['reply_sha256']=hashlib.sha256(raw.encode()).hexdigest()
        (out/'reply.txt').write_text(raw,encoding='utf8')
        plan,skills=parse_plan(raw,task)
        (out/'plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2),encoding='utf8')
        flow=sim['Flow'](skills,row)
        ns.update(_row=row,_log=log,_evidence=sim['evidence'],_flow=flow)
        phase='simulation'
        print('新计划通过 10 步验证，开始仿真')
        with deploy(deployment) as env:
            with Session(SessionConfig(integration='robouse',env_url=env.url,no_sam3=True,output_dir=str(out))) as s:
                row['simulation_started']=True
                try:sim['trial'](s,out,row,ns)
                finally:s.finish()
        phase='evaluation'
        finalize(out,row,flow,log)
    except Exception as exc:
        row['error']=phase+' '+type(exc).__name__+' '+str(exc)[:250]
        row['status']='REJECT' if phase=='validation' else 'ERROR'
        if row['simulation_started'] and phase=='simulation':
            try:finalize(out,row,flow,log)
            except Exception:pass
        print(row['error'])
    finally:
        for t in row['trace']:
            if t['state']=='RUNNING':t['state']='BLOCKED'
        if meta['request_attempted']:
            dest=out.with_suffix('.zip')
            with zipfile.ZipFile(dest,'w',zipfile.ZIP_DEFLATED) as z:
                z.writestr('report.json',json.dumps(row,ensure_ascii=False,indent=2))
                for pattern in ('reply.txt','plan.json','metrics.json','initial_state.json','*.png','*/*.png','*/calibration.json'):
                    for f in out.glob(pattern):
                        if f.is_file():z.write(f,f.relative_to(out))
            print('完成',sum(t['state']=='DONE' for t in row['trace']),'/10',row['status'],row.get('evaluation'))
            print('报告包',dest)
    return 0 if row['experiment_passed'] else 1

if __name__=='__main__':
    raise SystemExit(main())
