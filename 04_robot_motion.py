"""Day 4 | LIBERO 仿真：从当前抓取点向世界 +Z 请求 50 mm 平移。"""
import json, math, os, base64, io, tempfile
from pathlib import Path
from PIL import Image, ImageDraw

def save(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2, default=str))

def walk(obj, path=()):
    if isinstance(obj, dict):
        yield path, obj
        for k, val in obj.items():
            yield from walk(val, path + (str(k),))
    elif isinstance(obj, (tuple, list)):
        for i, val in enumerate(obj):
            yield from walk(val, path + (str(i),))
    elif isinstance(obj,str) and obj.lstrip().startswith(('{','[')):
        try: data=json.loads(obj)
        except ValueError: return
        yield from walk(data,path)

def vec(x,n):
    return isinstance(x,(list,tuple)) and len(x)==n and all(type(a) in (float,int) and math.isfinite(a) for a in x)

def unit(q):
    norm=math.hypot(*q)
    if abs(norm-1)>0.01: raise ValueError('四元数长度异常')
    return [a/norm for a in q]

def angles(q):
    w,x,y,z=unit(q)
    s=2*(w*y-z*x)
    if abs(s)>0.999999: raise ValueError("欧拉角接近奇异点，请检查位姿")
    return [math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),math.asin(s),
            math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))]

def quat(rpy):
    r,p,y=[v/2 for v in rpy]
    a,b,c=map(math.cos,(r,p,y))
    d,e,f=map(math.sin,(r,p,y))
    return [a*b*c+d*e*f,d*b*c-a*e*f,a*e*c+d*b*f,a*b*f-d*e*c]

def measure(data):
    choices=[]
    for path,d in walk(data):
        names='/'.join(path).lower()
        if any(k in names for k in ('camera','calib','target','preview','history','object','base_pose','joint','goal','action','waypoint')): continue
        if any(k in names for k in ('arm','grasp_site','eef','end_effector','gripper','robot0')) or d.get('arm')=='arm' or d.get('name')=='arm' or 'state' in path or not path:
            for key in ('actual_pose','grasp_site_pose','eef_pose','pose'):
                v=d.get(key)
                if vec(v,6): choices.append((names+'/'+key,list(v),quat(v[3:])))
            for prefix in ('actual_','grasp_site_','eef_','ee_',''):
                xyz=d.get(prefix+'position',d.get(prefix+'pos'))
                q=d.get(prefix+'quaternion',d.get(prefix+'quaternion_wxyz',d.get(prefix+'quat_wxyz',d.get(prefix+'quat'))))
                if vec(xyz,3) and vec(q,4):
                    choices.append((names+'/'+prefix+'position',list(xyz)+angles(q),unit(q)))
    if not choices: raise ValueError('未识别实测位姿')
    key,pose,q=choices[0]
    for _,other,u in choices[1:]:
        if math.dist(other[:3],pose[:3])>0.0001 or abs(sum(a*b for a,b in zip(q,u)))<0.999999:
            raise ValueError('多个位姿不一致')
    print('位姿来源',key,pose)
    return pose,q

def payload(res):
    return {k:getattr(res,k,None) for k in ('success','error','extra','text','content') if k in ('success','error','extra','text') or isinstance(getattr(res,k,None),str)}

def read_pose(session,folder,stage):
    for tool,args in [('view_env_state',{'step':-1}),('capture_scene',{'cameras':['agentview']})]:
        res=session.tools.call(tool,args)
        data=payload(res)
        save(folder/f'{stage}_{tool}.json',data)
        if res.success:
            try: return measure(data)
            except ValueError as e:
                print(e)
                if '未识别' not in str(e): raise
    raise RuntimeError(f'无法确认 {stage} 位姿，停止。请查看 {stage}_view_env_state.json 的 extra 字段。')

def photo(session,folder,stage):
    res=session.tools.call('capture_scene',{'cameras':['agentview']})
    if not res.success: raise RuntimeError(res.error)
    for item in res.images or []:
        for key in ('data','bytes','base64','b64','data_base64','image_bytes','data_b64','image_base64','png_bytes','path','image_path'):
            v=item.get(key) if isinstance(item,dict) else getattr(item,key,None)
            if isinstance(item,(bytes,str)): v=item
            try:
                if isinstance(v,str):
                    if len(v)<1024 and Path(v).is_file(): v=Path(v).read_bytes()
                    else: v=base64.b64decode(v.split(',')[-1],validate=True)
                if not isinstance(v,bytes): continue
                with Image.open(io.BytesIO(v)) as im:
                    im.convert('RGB').save(folder/f'{stage}.png')
                return
            except (ValueError,OSError): pass
    print('未识别相机图像封装，请查看本次 SDK 目录的 images 文件夹。')

def compare(folder):
    if not all((folder/f'{s}.png').exists() for s in ('before','after')): return
    imgs=[Image.open(folder/f'{s}.png').convert('RGB') for s in ('before','after')]
    w,h=imgs[0].size
    panel=Image.new('RGB',(2*w,h+32),'#17253b')
    for i,im in enumerate(imgs):
        panel.paste(im,(w*i,32))
        ImageDraw.Draw(panel).text((i*w+10,8),['BEFORE','AFTER'][i],fill='white')
    panel.save(folder/'compare.png')
    print('预览命令: code',folder/'compare.png')

def main():
    os.environ.update(MUJOCO_GL='egl',PYOPENGL_PLATFORM='egl',
        UNI_ROBOT_AGENT_CACHE_DIR='/mnt/data/cache/ura')
    from uni_robot_agent import DeploymentConfig,Session,SessionConfig,deploy
    root=Path('/mnt/data/experiments/day04')
    root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='lift_',dir=root))
    print('本次实验目录',out)
    cfg=DeploymentConfig(integration='robouse',task='libero-10-0',deploy_gpu=0)
    with deploy(cfg) as env:
        with Session(SessionConfig(integration='robouse',env_url=env.url,no_sam3=True,output_dir=str(out))) as session:
            p,q=read_pose(session,out,'before')
            photo(session,out,'before')
            target=p.copy()
            target[2]+=0.05
            args={'profile':'precision','targets':[{'arm':'arm','pose':target}],'max_steps':24}
            save(out/'command.json',args)
            print('请求目标',target)
            move=session.tools.call('move',args)
            info=payload(move)
            save(out/'move_result.json',info)
            print('工具状态',move.success,move.error)
            photo(session,out,'after')
            compare(out)
            end,u=read_pose(session,out,'after')
            result=session.finish()
            print('SDK 记录',result.session_dir)
    err=math.dist(end[:3],target[:3])*1000
    angle=2*math.acos(min(1.,abs(sum(a*b for a,b in zip(q,u)))))
    feedback={k:v for _,d in walk(info) for k,v in d.items() if k in ('pose_reached','targets_reached','stop_reason','steps_executed')}
    report=dict(before=p,target=target,after=end,delta_z_mm=1000*(end[2]-p[2]),
                position_error_mm=err,orientation_error_rad=angle,
                within_tolerance=err<=5 and angle<=0.05,tool_success=move.success,feedback=feedback)
    save(out/'metrics.json',report)
    print(json.dumps(report,indent=2,ensure_ascii=False))

if __name__=='__main__': main()
