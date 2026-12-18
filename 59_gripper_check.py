"""Day 25-D. Seed 24 diagnostic retest in custom LIBERO only. Offline by default."""
import argparse, json, math, runpy, tempfile, types, zipfile
from pathlib import Path
H=Path(__file__).resolve().parent
prev=runpy.run_path(str(H/'57_soup_recheck.py'))
batch=prev['batch']; sim=batch['sim']; b=sim['b']; check=batch['check']
motion=b['motion']

def initial(ex):
    st=ex['state']; arm=st['arms']['arm']; cp=arm['control_pose']
    xyz=list(cp['position']); q=cp['quaternion']
    check(st['ended'] is False and type(st['native_steps']) is int and st['native_steps']==0,'需新回合')
    check(len(xyz)==3 and len(q)==4 and all(map(math.isfinite,xyz+list(q))),'初始位姿无效')
    p=xyz+motion['angles'](motion['unit'](q))
    check(math.dist(p[3:],[-3.084,0,1.571])<.15,'腕部方向异常')
    if .68<=p[2]<=.73:
        check(math.dist(xyz,[-.048,0,.705])<=.04,'初始位置异常')
        return p,None
    check(.660<=p[2]<.680 and math.dist(xyz[:2],[-.048,0])<=.035,'超出低位恢复范围')
    check(.95<arm['gripper']<=1.01,'低位夹爪未充分打开')
    target=p.copy(); target[2]=.705
    return p,target

def clone(fn,**changes):
    return types.FunctionType(fn.__code__,dict(fn.__globals__,**changes),fn.__name__,fn.__defaults__,fn.__closure__)

def guarded_call(call,log):
    def dispatch(s,tool,args,file):
        if tool!='view_env_state' or file.name!='initial_state.json':
            if tool=='move':
                left=160-log['steps']
                check(left>0,'扫描预算用尽')
                args=dict(args,max_steps=min(left,args['max_steps']))
            data,imgs=call(s,tool,args,file)
            if tool=='move':
                state=data['extra']['state']; n=state['native_steps']
                check(state['ended'] is False and type(n) is int and log['steps']<n<=log['steps']+args['max_steps'],'扫描步数反馈异常')
                log['steps']=n
            return data,imgs
        check('initial' not in log,'禁止重复初始化')
        data,imgs=call(s,tool,args,file.with_name('scan_start.json'))
        p,target=initial(data['extra'])
        log.update(initial=p,target=target,steps=0,verified=False)
        print('初始高度 mm',round(p[2]*1000,2),'需要抬升',target is not None)
        if target is None:
            log['verified']=True
            return data,imgs
        cmd=dict(profile='precision',max_steps=24,position_tolerance_m=.005,
                 orientation_tolerance_rad=.05,targets=[dict(arm='arm',pose=target)])
        moved,_=call(s,'move',cmd,file.with_name('vertical.json'))
        ex=moved['extra']; fb=ex['feedback']; state=ex['state']; n=state['native_steps']
        log.update(steps=n,reason=fb.get('stop_reason'),measured=state['arms']['arm']['control_pose']['position'])
        check(state['ended'] is False and type(n) is int and 0<n<=24 and fb.get('pose_reached') is True
              and fb.get('stop_reason')=='pose_reached','抬升未确认到位，停止')
        current,imgs=call(s,'view_env_state',{'step':-1},file.with_name('after_vertical.json'))
        readings=log['lift_checks']=[]
        for label,e in [('动作反馈',ex),('状态复读',current['extra'])]:
            st=e['state']; u=b['pose'](e)
            arm=st['arms']['arm']; w=arm['gripper']; command=arm.get('gripper_command')
            error=math.dist(u[:3],target[:3])
            drift=math.dist(u[:2],p[:2])
            angle=math.dist(u[3:],p[3:])
            readings.append(dict(label=label,width=w,command=command,error_mm=1000*error,
                                 drift_mm=1000*drift,angle_rad=angle,steps=st['native_steps']))
            print(label,'开度',w,'指令',command,'位置误差 mm',round(error*1000,3))
            check(st['ended'] is False,'抬升时回合结束')
            check(type(st['native_steps']) is int and st['native_steps']==n,'抬升步数不一致')
            check(error<=.006,'抬升三维位置超差')
            check(drift<=.004,'抬升水平漂移超限')
            check(angle<=.05,'抬升姿态超差')
            check(.935<w<=1.01,'抬升后夹爪开度异常 '+str(w))
        if min(r['width'] for r in readings)<=.94:
            start_cmd=data['extra']['state']['arms']['arm'].get('gripper_command')
            check(isinstance(start_cmd,(float,int)) and .95<start_cmd<=1.01 and
                  all(r['command']==start_cmd for r in readings),'低开度时无法确认持续张开指令')
            check(abs(readings[0]['width']-readings[1]['width'])<=.001,'低开度时两次反馈不一致')
        log.update(verified=True,confirmed=u,lift_steps=n)
        print('抬升复核通过 高度 mm',round(u[2]*1000,2),'累计步数',n)
        return current,imgs
    return dispatch

def make_trial(live,log):
    cache={}
    def recover(images,cams):
        result=prev['recover'](images,cams,live)
        cache.update(images=images,cams=cams,result=result)
        return result
    def same_snapshot(images,cams):
        check(images is cache['images'] and cams is cache['cams'],'扫描快照不一致')
        sim['validate'](cache['result'])
        return cache['result']
    # The parent trial verifies both targets with SDK locate before returning the initial snapshot.
    scan=clone(b['scan'],v=dict(b['v'],detect=same_snapshot),
               obs=dict(b['obs'],call=guarded_call(b['obs']['call'],log)))
    return clone(sim['trial'],b=dict(b,scan=scan),v=dict(sim['v'],recover=recover))

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--simulate',action='store_true')
    ap.add_argument('--report',type=Path,default=H/'day25c_y1rtvhkf.zip')
    ap.add_argument('--source',type=Path,default=H/'day24c_seed11_dqe13f4m.zip')
    args=ap.parse_args()
    with zipfile.ZipFile(args.report) as z:
        def offline(session,tool,params,file):
            record=json.loads(z.read('seed_24/'+file.name))
            if tool=='move':
                check(math.dist(record['request']['targets'][0]['pose'],params['targets'][0]['pose'])<.0001,'回放目标不一致')
            return record['response'],[]
        replay_log={}
        guarded_call(offline,replay_log)(None,'view_env_state',{'step':-1},Path('initial_state.json'))
        check(replay_log.get('verified') and replay_log.get('lift_steps')==16,'历史回放异常')
    print('Day 25-C 第16步离线复核通过')
    plan,skills=batch['load'](args.source)
    sim['controller']()
    if not args.simulate:
        print('离线预检通过，未启动仿真')
        return
    cfg=json.loads((H/'day15f_prepare.json').read_text())
    task=Path(cfg['candidate']).resolve()
    check(cfg['ready'] and cfg['fixed_state_removed'] and task.parent.parent==H and task.parent.name.startswith('day15f_')
          and task.name=='libero-10-0' and (task/'task.md').is_file(),'任务副本异常')
    import uni_robot_agent as sdk
    out=Path(tempfile.mkdtemp(prefix='day25d_',dir=H))
    live={};log={}
    one=clone(batch['run_one'],sim=dict(sim,trial=make_trial(live,log)))
    row=one(24,out,task,skills,sdk)
    row.update(live_detector=live,pose_recovery=log,diagnostic_retest=True)
    clone(batch['save'],SEEDS=(24,))(out,plan,[row])
    with zipfile.ZipFile(out.with_suffix('.zip'),'a',zipfile.ZIP_DEFLATED) as z:
        for name in ['scan_start.json','vertical.json','after_vertical.json']:
            f=out/'seed_24'/name
            if f.is_file():z.write(f,f.relative_to(out))
    print('Seed 24 单独补测',row['outcome'],row.get('error') or row.get('evaluation'))
    if row['outcome']!='PASS':raise SystemExit(1)
if __name__=='__main__':main()
