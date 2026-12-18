"""Day 17-C. Separate observation and execution. Fresh custom LIBERO simulation, seed 11 only."""
from pathlib import Path
import argparse,runpy,json,hashlib,inspect,tempfile,zipfile,types,math
import numpy as np
from PIL import Image
H=Path(__file__).resolve().parent
b=runpy.run_path(str(H/'26_basket_views.py'))
v=runpy.run_path(str(H/'27_lid_recovery.py'))
def check(test,msg):
    if not test:raise RuntimeError(msg)
def controller():
    for name,sha in [('11_dual_pick_v2.py','2166e3a4b56bb8e7f60ec9d81347029873b69e46bf43738b7053e3b6f51ce15b'),('11_dual_pick_v3.py','d6e78f3c75f1e94e9829a14b095d100ada62c1cba89cd9d43634d27488552cdb')]:
        check(hashlib.sha256((H/name).read_bytes()).hexdigest()==sha,'控制器版本不符 '+name)
    code=runpy.run_path(str(H/'11_dual_pick_v3.py'))['build']((H/'11_dual_pick_v2.py').read_text(encoding='utf-8-sig'))
    print('控制器初始检查和第二罐复核逻辑')
    print('\n'.join(code.splitlines()[314:329]))
    lines=code.splitlines()
    for i,line in enumerate(lines):
        if '初始状态异常' in line:
            print('\n'.join(lines[max(0,i-5):i+1]))
    ns=dict(__name__='day17_controller',__file__=str(H/'11_dual_pick_v2.py'))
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
def read_ref(ref):
    ref=ref.resolve()
    check(ref.parent==H and ref.name.startswith('day17a_') and ref.is_dir(),'请指定 Day17A 目录')
    with zipfile.ZipFile(ref.with_suffix('.zip')) as z:
        old=json.loads(z.read('report.json'))
    check(old.get('seed')==11 and old.get('mode')=='sim' and old.get('basket')=='REVIEW','扫描记录不匹配')
    centers=[];cams=[]
    for k in 'AB':
        path=ref/k
        im=np.array(Image.open(path/'robot0_eye_in_hand.png').convert('RGB'),dtype=np.int16)
        center=b['rim'](im)
        check(center is not None,'篮口不完整')
        centers.append(center)
        c=json.loads((path/'calibration.json').read_text())['robot0_eye_in_hand']
        check(c['calibration']['status']=='valid' and c['image_size']==[320,320],'参考标定异常')
        cams.append(c)
    xyz=basket(dict(basket_candidate=b['cv']['geometry'](cams,centers)))
    check(math.dist(xyz,basket(old))<.001,'篮口复算不一致')
    print('Seed 11 篮口复算',xyz,'独立扫描消耗',old['steps'])
    return old,xyz

def same_scene(ref,images,cams):
    path=ref/'initial'
    old=json.loads((path/'calibration.json').read_text())
    for name,image,c in zip(v['C'],images,cams):
        ref_image=np.asarray(Image.open(path/(name+'.png')).convert('RGB'))
        check(np.array_equal(image,ref_image),'画面变化，拒绝复用篮口 '+name)
        for field in ['intrinsic_K','T_world_from_optical','image_size']:
            check(np.allclose(c[field],old[name][field],atol=1e-8,rtol=0),'标定变化 '+field)

def publish_initial(d,images):
    # Only expose the current session's verified snapshots to the V3 controller.
    for camera,expected in zip(v['C'],images):
        name=camera+'.png'
        src=d/'initial'/name
        dst=d/name
        with dst.open('xb') as handle:
            handle.write(src.read_bytes())
        with Image.open(dst) as im:
            check(np.array_equal(np.asarray(im.convert('RGB')),expected),name+' 初始图片校验失败')
    for name in ('capture.json','agentview_ref.json','robot0_eye_in_hand_ref.json','calibration.json'):
        src=d/'initial'/name
        if src.is_file():
            with (d/name).open('xb') as handle:
                handle.write(src.read_bytes())
    print('本轮两张初始图已复制至控制器目录并逐像素核验')

def trial(s,d,row,ns,ref,oldrow,xyz):
    def snap(session,path):
        images,cams=b['snap'](session,path)
        if path.name=='initial':
            same_scene(ref,images,cams)
            r=v['recover'](images,cams)
            validate(r)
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
        return images,cams
    images,_=snap(s,d/'initial')
    publish_initial(d,images)
    row['images_verified']=True
    check(len(row['lids'])==len(oldrow['lids'])==2 and all(math.dist(a,c)<.003 for a,c in zip(row['lids'],oldrow['lids'])),'罐盖位置变化')
    current,_=b['obs']['call'](s,'view_env_state',{'step':-1},d/'preflight.json')
    ex=current['extra'];st=ex['state'];n=st['native_steps']
    row['start_state']={k:st.get(k) for k in ['native_steps','ended','arms']}
    check(n==0 and st['ended'] is False and math.dist(b['pose'](ex)[:3],[-.048,0,.705])<.04,'新回合初始状态异常')
    print('画面、标定和罐盖复核通过。实测起始步数',n,'篮口',xyz)
    if input('输入 PICK 启动 Seed 11 仿真抓取，其他输入退出 > ').strip()!='PICK':
        row['stopped']='user';return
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
    ns['execute'](s,d,row['lids'],xyz)
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--simulate',action='store_true');ap.add_argument('--ref',type=Path,default=H/'day17a_424zzsxp');a=ap.parse_args()
    out=Path(tempfile.mkdtemp(prefix='day17c_',dir=H))
    row={'seed':11,'mode':'sim' if a.simulate else 'check'}
    try:
        ns=controller()
        oldrow,xyz=read_ref(a.ref)
        row.update(reference=a.ref.name,basket_xyz=xyz,scan_steps_separate=oldrow['steps'])
        p=json.loads((H/'day15f_prepare.json').read_text());task=Path(p['candidate']).resolve()
        check(p['ready'] and p['fixed_state_removed'] and task.parent.parent==H and task.parent.name.startswith('day15f_') and task.name=='libero-10-0' and (task/'task.md').is_file(),'任务副本异常')
        print('控制器和任务副本检查通过')
        if not a.simulate:return
        from uni_robot_agent import DeploymentConfig,Session,SessionConfig,deploy
        cfg=DeploymentConfig(integration='robouse',task='libero-10-0',task_dir=task,runtime_profile='libero',seed=11,deploy_gpu=0)
        with deploy(cfg) as env:
            with Session(SessionConfig(integration='robouse',env_url=env.url,no_sam3=True,output_dir=str(out))) as s:
                try:trial(s,out,row,ns,a.ref,oldrow,xyz)
                finally:s.finish()
    except Exception as e:
        row['error']=type(e).__name__+' '+str(e)[:400]
        raise
    finally:
        results=list(out.glob('robouse_tools_*/result.json'))
        if len(results)==1:
            ev=json.loads(results[0].read_text())
            row['evaluation']={k:ev.get(k) for k in ('task_success','accepted','steps','failure_category','stop_reason')}
            print('评估',row['evaluation'])
        dest=out.with_suffix('.zip')
        with zipfile.ZipFile(dest,'w',zipfile.ZIP_DEFLATED) as z:
            z.writestr('report.json',json.dumps(row,ensure_ascii=False,indent=2))
            for f in [*out.glob('*.png'),out/'metrics.json',*out.glob('*/robot0_eye_in_hand.png'),*out.glob('*/calibration.json'),*out.glob('*/agentview.png')]:
                if f.is_file():z.write(f,f.relative_to(out))
        print('报告包',dest)
if __name__=='__main__':main()
