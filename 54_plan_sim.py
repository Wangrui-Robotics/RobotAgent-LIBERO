"""Day 24-B. Dispatch a locally validated dual-can plan in one custom LIBERO simulation. Default: offline only."""
from pathlib import Path
import argparse,runpy,json,hashlib,inspect,tempfile,zipfile,types,math
import numpy as np
H=Path(__file__).resolve().parent
b=runpy.run_path(str(H/'26_basket_views.py'))
v=runpy.run_path(str(H/'27_lid_recovery.py'))
def check(test,msg):
    if not test:raise RuntimeError(msg)
def handoff(p,width,n,end,expected):
    return (end is False and type(n)==int and n==expected and 0<n<=160 and
            .935<width<=1.01 and len(p)==6 and all(map(math.isfinite,p)) and
            math.dist(p[:3],[-.065,.305,.705])<=.006 and math.dist(p[3:],[-3.084,0,1.571])<.15)
def evidence(before,after,pixel,closed,lifted):
    from PIL import Image
    y,x=map(round,pixel)
    check(7<=x<313 and 7<=y<313,'目标区域越界')
    def roi(path):
        with Image.open(path) as im:
            check(im.size==(320,320),'相机图像尺寸异常')
            return np.asarray(im.convert('RGB'),dtype=np.int16)[y-7:y+8,x-7:x+8]
    delta=float(np.abs(roi(before)-roi(after)).mean())
    ok=(.55<=closed<=.91 and .55<=lifted<=.91 and abs(closed-lifted)<=.09 and delta>=20)
    return dict(closed=closed,lifted=lifted,delta=delta,passed=bool(ok))

binding=runpy.run_path(str(H/'53_skill_binding.py'))

def inputs(args):
    plan,digest=binding['load_plan'](args.source,args.validated)
    skills=binding['bind'](plan)
    with zipfile.ZipFile(args.bindings) as z:
        report=binding['read'](z,'report.json')
        check(report['reply_sha256']==digest and report['execution'] is False,'Day 24-A 来源不符')
        check(binding['read'](z,'bindings.json')==skills,'技能映射与本地白名单不符')
    return plan,digest,skills

class Flow:
    def __init__(self,skills,row):
        self.skills=skills
        self.trace=row['trace']=[]
    def enter(self,*step):
        i=len(self.trace)
        check(not i or self.trace[-1]['state']=='DONE','前一步未完成')
        check(i<len(self.skills) and self.skills[i]['step']==list(step),'计划与控制器阶段不一致')
        self.trace.append(dict(self.skills[i],state='RUNNING'))
        print('计划',i+1,'/10',*step,flush=True)
    def done(self,tick):
        check(self.trace[-1]['state']=='RUNNING','重复结束步骤')
        self.trace[-1].update(state='DONE',end_step=tick)

LIFT_BLOCK="""
        key=('tomato_sauce','alphabet_soup')[j]
        before=out/('agentview.png' if j==0 else 'tomato_final.png')
        verdict=_evidence(before,out/(name+'_lifted.png'),_row['targets'][key]['pixels'][0],held,width)
        _log['lifts'][name]=verdict
        print(name,'提升复核',verdict)
        if not verdict['passed']: raise RuntimeError(name+' 提升证据不足，停止搬运')"""

def instrument(code):
    # Compile only local, hash-checked source. The plan is data, never Python.
    start=code.index("    if width<.95: grip('initial_open'")
    pick=code.index("        if width<.90: raise",start)
    lift=code.index("        go(name+'_lift'",pick)
    place=code.index("        # 篮口",lift)
    end=code.index("    print('两轮动作执行完成",place)
    block="""    def pick(j,name,x,y,z):
        nonlocal held
        if j==0 and width<.95: grip('initial_open','release')
"""+code[pick:lift]+"""    def verify_lift(j,name,x,y,z):
"""+code[lift:place]+LIFT_BLOCK+"""
    def place(j,name,x,y,z):
        nonlocal held
"""+code[place:end]+"""
    dispatch={'pick':pick,'verify_lift':verify_lift,'place':place}
    objects={'tomato_sauce':(0,'tomato'),'alphabet_soup':(1,'soup')}
    for skill in _flow.skills[3:9]:
        step=skill['step']
        op,subject=step[:2]
        j,name=objects[subject]
        if name!=skill['object_id'] or (op=='place' and step[2:]!=['basket']):
            raise RuntimeError('绑定对象异常')
        _flow.enter(*step)
        dispatch[op](j,name,*lids[j])
        _flow.done(n)
"""
    return code[:start]+block+code[end:]

def controller():
    for name,sha in [('11_dual_pick_v2.py','2166e3a4b56bb8e7f60ec9d81347029873b69e46bf43738b7053e3b6f51ce15b'),('11_dual_pick_v3.py','d6e78f3c75f1e94e9829a14b095d100ada62c1cba89cd9d43634d27488552cdb')]:
        check(hashlib.sha256((H/name).read_bytes()).hexdigest()==sha,'控制器版本不符 '+name)
    code=runpy.run_path(str(H/'11_dual_pick_v3.py'))['build']((H/'11_dual_pick_v2.py').read_text(encoding='utf-8-sig'))
    ns=dict(__name__='day17_controller',__file__=str(H/'11_dual_pick_v2.py'))
    guard="if end or n!=0 or not .68<p[2]<.74: raise RuntimeError('初始状态异常')"
    check(code.count(guard)==1,'V3 初始检查版本不符')
    code=code.replace(guard,"if not _handoff(p,width,n,end,_scan_end): raise RuntimeError('扫描交接状态异常')")
    code=instrument(code)
    ns.update(_handoff=handoff,_scan_end=None)
    exec(compile(code,'day17_controller','exec'),ns)
    inspect.signature(ns['execute']).bind(None,None,None,None)
    return ns
def validate(r):
    check(r['status']=='MATCHED','罐头需复核，停止')
    lids=[]
    for n in b['cv']['NAMES']:
        t=r['targets'][n];p=t['point_xyz']
        check(.49<p[2]<.54 and -.16<p[0]<-.04 and -.22<p[1]<.12 and max(t['reprojection_errors_px'])<=3,'罐头位置超出试验范围')
        lids.append(p)
    check(lids[0][1]>0>lids[1][1] and math.dist(*lids)>.10,'目标关系异常')
    return lids
def basket(row):
    g=row.get('basket_candidate')
    check(g and max(g['reprojection_errors_px'])<1 and g['ray_angle_deg']>15,'篮口需重新观察')
    x,y,z=g['point_xyz']
    check(abs(x)<.045 and .21<y<.31 and .555<z<.595,'篮口超出试验范围')
    return [x,y,z]
def trial(s,d,row,ns):
    flow=ns['_flow']
    flow.enter('locate','both_cans')
    def snap(session,path):
        images,cams=b['snap'](session,path)
        if path.name=='initial':
            r=v['recover'](images,cams)
            validate(r)
            runpy.run_path(str(H/'30_seed11_paths.py'))['publish_initial'](d,images)
            sid=json.loads((path/'capture.json').read_text())['response']['extra']['snapshot_id']
            lids=[]
            for name in b['cv']['NAMES']:
                t=r['targets'][name]
                args=dict(method='triangulate',snapshot_id=sid,observations=[dict(camera=c,pixel=p) for c,p in zip(v['C'],t['pixels'])])
                data,_=b['obs']['call'](s,'locate',args,d/(name+'_locate.json'))
                g=next((x for x in b['obs']['find'](data,'geometry') if isinstance(x,dict) and 'valid' in x),{})
                check(g.get('valid') and g.get('in_front')==[True,True] and g['ray_angle_deg']>=10 and max(g['reprojection_errors_px'])<=3 and math.dist(g['point_xyz'],t['point_xyz'])<.003,'SDK 复核未通过')
                lids.append(g['point_xyz'])
            row['lids']=lids
            flow.done(0)
            flow.enter('scan','basket')
        return images,cams
    fn=b['scan']
    types.FunctionType(fn.__code__,dict(fn.__globals__,snap=snap))(s,d,row)

    xyz=basket(row)
    n=row['steps']
    check(type(n)==int and 0<n<=160,'扫描后步数不足或未知')
    row['scan_end']=n
    print('扫描步数',n,'剩余',520-n,'罐盖',row['lids'],'篮口',xyz)
    for k in ['A','B']:print(d/k/'robot0_eye_in_hand.png')
    flow.done(n)
    flow.enter('review','basket')
    passed,reason=auto_review(d,row)
    row['auto_review']['passed']=passed
    row['auto_review']['reason']=reason
    print('自动复核结果',reason)

    if not passed:
        row['stopped']='auto_review'
        print('停止本轮，不执行抓取')
        return

    print('AUTO PICK 自动开始仿真抓取')
    flow.done(n)
    ns['_scan_end']=n
    old=ns['call']
    ended=False
    def guarded(session,tool,args,*a,**kw):
        nonlocal n,ended
        if tool not in ('capture_scene','view_env_state','locate'):
            cost=args.get('max_steps',args.get('steps'))
            check(not ended and type(cost)==int and 0<cost<=520-n,'回合已结束或动作预算不足')
        result=old(session,tool,args,*a,**kw)
        if tool not in ('capture_scene','view_env_state','locate'):
            obj=result[0];st=obj.get('response',obj).get('extra',{}).get('state',{})
            if 'native_steps' not in st:
                st=next((x for x in b['obs']['find'](obj,'state') if isinstance(x,dict) and 'native_steps' in x),st)
            check('native_steps' in st and 'ended' in st,'缺少步数反馈')
            n=st['native_steps'];ended=st['ended']
            row['last_step']=n
        return result
    ns['call']=guarded
    try:ns['execute'](s,d,row['lids'],xyz)
    except ns['EpisodeEnded'] as exc:
        if str(exc) not in ('soup_release 收到回合结束信号','soup_settle 收到回合结束信号'):raise
        check(flow.trace[-1]['step']==['place','alphabet_soup','basket'],'非预期终止阶段')
        row['terminal_signal']=str(exc)
        flow.done(n)
    flow.enter('evaluate','task')

def audit(row,m):
    assess=runpy.run_path(
        str(H/'33_batch_retry.py')
    )['assess']

    acts=m.get('actions',[])

    if acts and acts[0].get('stage')=='initial_open':
        x=acts[0]

        valid=(
            x.get('tool')=='release'
            and x.get('ended') is False
            and x.get('reason')=='requested_step_budget'
            and x.get('native_steps')==row.get('scan_end',-99)+12
            and .94<x.get('opening',0)<=1.01
        )

        if valid:
            row['initial_open_verified']=True
            m=dict(m,actions=acts[1:])

    return assess(row,m)



def auto_review(d,row):
    from PIL import Image
    import numpy as np

    print("="*55)
    print("Day 24-B 自动视觉复核")
    print("="*55)

    g=row["basket_candidate"]
    report={}
    row["auto_review"]=report

    report["cans"]=row.get("cans")

    if row.get("cans")!="MATCHED":
        return False,"双罐定位未通过"

    error=max(g["reprojection_errors_px"])
    angle=g["ray_angle_deg"]

    report["error_px"]=error
    report["angle_deg"]=angle

    print("最大重投影误差",round(error,4))
    print("双视角夹角",round(angle,3))

    if not error<.5:
        return False,"重投影误差过大"

    if not 20<angle<26:
        return False,"双视角夹角异常"

    centers=[]

    for key in ("A","B"):

        path=d/key/"robot0_eye_in_hand.png"

        if not path.is_file():
            return False,"缺少腕部相机图片"

        with Image.open(path) as im:
            a=np.array(
                im.convert("RGB"),
                dtype=np.int16
            )

        if a.shape!=(320,320,3):
            return False,"图片尺寸异常"

        center=b["rim"](a)

        if center is None:
            return False,key+"视角篮口不完整"

        centers.append(center)

        y,x=map(round,center)

        roi=a[y-40:y+40,x-40:x+40]

        if roi.shape!=(80,80,3):
            return False,"篮口区域越界"

        color=float(
            (np.ptp(roi,axis=2)>45).mean()
        )

        bright=float(
            (roi.min(axis=2)>165).mean()
        )

        report[key]=dict(
            center=center,
            color_ratio=color,
            bright_ratio=bright
        )

        print(
            key,
            "篮口中心",center,
            "彩色占比",round(color,4),
            "亮色占比",round(bright,4)
        )

        if color>.02:
            return False,key+"视角疑似彩色遮挡"

        if not .30<bright<.70:
            return False,key+"视角亮度分布异常"

    if centers!=row["centers_yx"]:
        return False,"篮口中心复核不一致"

    (y1,x1),(y2,x2)=centers

    dy=abs(y2-y1)
    dx=x2-x1

    report["dy"]=dy
    report["dx"]=dx

    print("纵向偏差",dy)
    print("横向位移",dx)

    if dy>3:
        return False,"纵向偏差过大"

    if not 75<dx<95:
        return False,"横向位移异常"

    return True,"自动视觉复核通过"


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--simulate',action='store_true')
    ap.add_argument('--seed',type=int,choices=[11],default=11)
    ap.add_argument('--source',type=Path,default=H/'day23b_r52rwcgd.zip')
    ap.add_argument('--validated',type=Path,default=H/'day23c_0qwgl33i.zip')
    ap.add_argument('--bindings',type=Path,default=H/'day24a__zaj0eq7.zip')
    a=ap.parse_args()
    plan,digest,skills=inputs(a)
    ns=controller()
    row=dict(seed=a.seed,mode='sim' if a.simulate else 'check',model_called=False,
             reply_sha256=digest,status='INCOMPLETE',experiment_passed=False)
    flow=Flow(skills,row)
    log=dict(mode='clean',lifts={})
    row['grasp_test']=log
    ns.update(_row=row,_log=log,_evidence=evidence,_flow=flow)
    print('计划与技能绑定预检通过',len(skills),'步')
    if not a.simulate:
        print('离线检查结束，未启动仿真')
        return
    out=Path(tempfile.mkdtemp(prefix='day24b_seed11_',dir=H))
    try:
        p=json.loads((H/'day15f_prepare.json').read_text());task=Path(p['candidate']).resolve()
        check(p['ready'] and p['fixed_state_removed'] and task.parent.parent==H and task.parent.name.startswith('day15f_') and task.name=='libero-10-0' and (task/'task.md').is_file(),'任务副本异常')
        print('控制器和任务副本检查通过')
        if not a.simulate:return
        from uni_robot_agent import DeploymentConfig,Session,SessionConfig,deploy
        cfg=DeploymentConfig(integration='robouse',task='libero-10-0',task_dir=task,runtime_profile='libero',seed=a.seed,deploy_gpu=0)
        with deploy(cfg) as env:
            with Session(SessionConfig(integration='robouse',env_url=env.url,no_sam3=True,output_dir=str(out))) as s:
                try:trial(s,out,row,ns)
                finally:s.finish()
    except Exception as e:
        row['error']=type(e).__name__+' '+str(e)[:400]
        raise
    finally:
        results=list(out.glob('robouse_tools_*/result.json'))
        if len(results)==1:
            ev=json.loads(results[0].read_text())
            row['evaluation']={k:ev.get(k) for k in ('accepted','task_success','failure_category','steps','stop_reason')}
            m=json.loads((out/'metrics.json').read_text()) if (out/'metrics.json').is_file() else {}
            row['status']=audit(row,m)
            actions=m.get('actions',[])
            complete=(row['status']=='PASS' and len(flow.trace)==10
                and flow.trace[-1]['state']=='RUNNING'
                and all(log['lifts'].get(k,{}).get('passed') for k in ('tomato','soup'))
                and [x['stage'] for x in actions if x['tool']=='grasp']==['tomato_close','soup_close'])
            if complete: flow.done(ev['steps'])
            row['experiment_passed']=complete
            print('单回合',row['status'],'含扫描',row.get('steps'),'总步数',ev.get('steps'))
            print('评估',row['evaluation'])
        if flow.trace and flow.trace[-1]['state']=='RUNNING':
            flow.trace[-1]['state']='BLOCKED'
        print('计划完成',sum(t['state']=='DONE' for t in flow.trace),'/10 实验通过',row['experiment_passed'])
        dest=out.with_suffix('.zip')
        with zipfile.ZipFile(dest,'w',zipfile.ZIP_DEFLATED) as z:
            z.writestr('plan.json',json.dumps(plan,ensure_ascii=False,indent=2))
            z.writestr('report.json',json.dumps(row,ensure_ascii=False,indent=2))
            for f in [*out.glob('*.png'),out/'metrics.json',out/'initial_state.json',*out.glob('*/robot0_eye_in_hand.png'),*out.glob('*/calibration.json'),*out.glob('*/agentview.png')]:
                if f.is_file():z.write(f,f.relative_to(out))
        print('报告包',dest)
    if not row['experiment_passed']:raise SystemExit(1)
if __name__=='__main__':main()
