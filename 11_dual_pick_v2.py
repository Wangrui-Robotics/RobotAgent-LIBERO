"""Day 10 | 仅对应已核验的 LIBERO-10-0 仿真布局。复用 Day 07 人工选点与 Day 09 标定。"""
import math, os, json, base64, io, tempfile, argparse
from pathlib import Path

from PIL import Image

from PIL import ImageDraw
CAMS = ('agentview','robot0_eye_in_hand')
ROOT = Path('/mnt/data/experiments/day09')
def save(p,obj):
    p.write_text(json.dumps(obj,ensure_ascii=False,indent=2,default=str),encoding='utf8')

def find(o,key):
    if isinstance(o,str) and o.strip().startswith(('{','[')):
        try: o=json.loads(o)
        except ValueError: return
    if isinstance(o,dict):
        if key in o: yield o[key]
        for v in o.values(): yield from find(v,key)
    if isinstance(o,(list,tuple)):
        for v in o: yield from find(v,key)

def call(s,name,args,file):
    r=s.tools.call(name,args)
    data={k:getattr(r,k,None) for k in ('success','error','extra','text','snapshot_id','geometry')}
    if isinstance(getattr(r,'content',None),str): data['content']=r.content
    data={k:v for k,v in data.items() if v is not None}
    save(file,dict(request=args,response=data))
    if not r.success: raise RuntimeError(str(r.error)+' 详见 '+str(file))
    return data,getattr(r,'images',None)

def decode(item):
    if isinstance(item,Image.Image): return item.convert('RGB')
    for k in 'data bytes base64 b64 data_base64 image_bytes data_b64 image_base64 png_bytes path image_path'.split():
        v=item if isinstance(item,(bytes,str)) else item.get(k) if isinstance(item,dict) else getattr(item,k,None)
        try:
            if isinstance(v,str):
                v=Path(v).read_bytes() if len(v)<1024 and Path(v).is_file() else base64.b64decode(v.split(',')[-1],validate=True)
            if isinstance(v,bytes): return Image.open(io.BytesIO(v)).convert('RGB')
        except (ValueError,OSError): pass
    raise ValueError('无法读取 SDK 图片，请检查本次 images 目录')

def capture(s,out):
    # 单相机仅用于验证图像顺序。定位只使用最后一次联合快照中的原图和 ID。
    refs=[]
    for c in CAMS:
        _,imgs=call(s,'capture_scene',{'cameras':[c]},out/(c+'_ref.json'))
        refs.append(decode(imgs[0]))
    d,imgs=call(s,'capture_scene',{'cameras':list(CAMS)},out/'capture.json')
    ids={v for v in find(d,'snapshot_id') if isinstance(v,str) and v.strip()}
    if len(ids)!=1: raise ValueError('无法得到唯一快照编号，请查看 capture.json')
    pair=[decode(i) for i in imgs]
    if len(pair)!=2: raise ValueError('联合快照未返回两幅图')
    def error(a,b):
        if a.size!=b.size: return float('inf')
        from PIL import ImageChops,ImageStat
        return max(ImageStat.Stat(ImageChops.difference(a,b)).mean)
    order=[]
    for ref in refs:
        scores=[error(ref,im) for im in pair]
        if min(scores)>3 or max(scores)-min(scores)<2: raise ValueError('相机顺序无法核实，请检查 capture.json')
        order.append(scores.index(min(scores)))
    if len(set(order))!=2: raise ValueError('相机对应关系不唯一')
    images=[pair[i] for i in order]
    for c,im in zip(CAMS,images): im.save(out/(c+'.png'))
    return ids.pop(),images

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

    return pose,q

def payload(res):
    return {k:getattr(res,k,None) for k in ('success','error','extra','text','content') if k in ('success','error','extra','text') or isinstance(getattr(res,k,None),str)}

def dot(a,b): return sum(x*y for x,y in zip(a,b))
def sub(a,b): return [x-y for x,y in zip(a,b)]
def ray(cam,pixel):
    if cam['calibration']['status']!='valid' or cam['image_size']!=[320,320]:
        raise ValueError('需要有效的 320×320 标定')
    K,T=cam['intrinsic_K'],cam['T_world_from_optical']
    r,c=pixel
    d=[(c-K[0][2])/K[0][0],(r-K[1][2])/K[1][1],1]
    return [row[3] for row in T[:3]],[dot(row,d) for row in T[:3]]

def project(cam,p):
    T,K=cam['T_world_from_optical'],cam['intrinsic_K']
    diff=sub(p,[r[3] for r in T[:3]])
    x,y,z=[dot(a,diff) for a in zip(*(r[:3] for r in T[:3]))]
    if z<=0: raise ValueError('点位于相机后方')
    return [K[1][1]*y/z+K[1][2],K[0][0]*x/z+K[0][2]]

def solve(cams,pix):
    (a,d),(b,e)=[ray(c,p) for c,p in zip(cams,pix)]
    m,n,k=dot(d,d),dot(e,e),dot(d,e)
    det=m*n-k*k
    if det<1e-7: raise ValueError('射线近似平行')
    u,v=dot(d,sub(b,a)),dot(e,sub(b,a))
    t,h=(n*u-k*v)/det,(k*u-m*v)/det
    if min(t,h)<=0: raise ValueError('错误对应点')
    p=[(a[i]+t*d[i]+b[i]+h*e[i])/2 for i in range(3)]
    err=[math.dist(project(c,p),w) for c,w in zip(cams,pix)]
    return dict(point_xyz=p,reprojection_errors_px=err,angle_deg=math.degrees(math.acos(k/math.sqrt(m*n))))

def load(f):
    return json.loads(f.read_text(encoding='utf8'))

def response(path):
    obj=load(path)
    if not isinstance(obj,dict): raise ValueError(f'{path} 应为 JSON 对象')
    return obj['response'] if isinstance(obj.get('response'),dict) else obj

def extra(folder,name):
    return response(folder/(name+'.json'))['extra']

def prepare(s,out,ref):
    sid,images=capture(s,out)
    old=extra(ref,'capture')
    new=extra(out,'capture')
    for name,im in zip(CAMS,images):
        with Image.open(ref/(name+'.png')) as src:
            if src.size!=im.size or src.convert('RGB').tobytes()!=im.tobytes():
                raise ValueError(name+' 初始图像与扫描时不同，停止复用，请重新定位')
        for key in ('T_world_from_optical','intrinsic_K','image_size'):
            if old['camera_calibration'][name][key]!=new['camera_calibration'][name][key]:
                raise ValueError('相机标定发生变化')
    rec=load(ref/'tomato_sauce_candidate.json')
    args=rec['request']
    if args['snapshot_id']!=old['snapshot_id'] or args['method']!='triangulate':
        raise ValueError('历史快照不匹配')
    args=dict(method='triangulate',snapshot_id=sid,observations=args['observations'])
    data,_=call(s,'locate',args,out/'locate.json')
    geo=next(v for v in find(data,'geometry') if isinstance(v,dict) and 'valid' in v)
    lid=geo.get('point_xyz') or next(find(data,'point_xyz'),None)
    if (geo['valid'] is not True or not vec(lid,3) or math.dist(lid,rec['point_xyz'])>.003
        or max(geo['reprojection_errors_px'])>3 or geo['angle_deg' if 'angle_deg' in geo else 'ray_angle_deg']<5
        or geo['in_front']!=[True,True]):
        raise ValueError('本轮罐盖定位不一致')
    basket=load(ref/'basket.json')
    g=solve([extra(ref,n)['camera_calibration'][CAMS[1]] for n in ('viewA','viewB')],basket['pixels'])
    x,y,z=g['point_xyz']
    if (math.dist([x,y,z],basket['geometry']['point_xyz'])>.001 or
        not (-.11<x<.10 and .225<y<.355 and .49<z<.60 and g['angle_deg']>=10 and max(g['reprojection_errors_px'])<=3)):
        raise ValueError('篮口复算未通过')
    save(out/'reference.json',dict(source=str(ref),basket=g,lid=lid))
    print('初始双图和标定一致。罐盖',lid,'复用篮口',[x,y,z])
    soup_args=dict(method='triangulate',snapshot_id=sid,observations=[
        dict(camera=CAMS[0],pixel=[162,80]),dict(camera=CAMS[1],pixel=[226,282])])
    data,_=call(s,'locate',soup_args,out/'soup_locate.json')
    gg=next(v for v in find(data,'geometry') if isinstance(v,dict) and 'valid' in v)
    soup=gg.get('point_xyz') or next(find(data,'point_xyz'),None)
    if (not gg['valid'] or not vec(soup,3) or math.dist(soup,[-.10032,-.17158,.51333])>.005
        or max(gg['reprojection_errors_px'])>3 or gg.get('ray_angle_deg',0)<10 or gg.get('in_front')!=[True,True]):
        raise ValueError('蓝橙罐未通过定位复核')
    if math.dist(lid,[-.10527,.04439,.51675])>.005 or math.dist([x,y,z],[.00881,.25889,.57583])>.006:
        raise ValueError('当前布局不适用本次双罐试验')
    return [lid,soup],[x,y,z]

LIMIT=520
class EpisodeEnded(Exception): pass

def execute(s,out,lids,basket):
    report=dict(lids=lids,basket=basket,limit=LIMIT,actions=[])
    def flush(): save(out/'metrics.json',report)
    def state(label):
        data,_=call(s,'view_env_state',{'step':-1},out/(label+'_state.json'))
        st=data['extra']['state']
        arm=st['arms']['arm']
        p,q=measure({'state':st})
        return p,q,arm['gripper'],st['native_steps'],st['ended']
    p,q0,width,n,end=state('initial')
    if end or n!=0 or not .68<p[2]<.74: raise RuntimeError('初始状态异常')
    rpy=p[3:]
    held=None
    def act(label,tool,args):
        nonlocal p,width,n
        if n>=LIMIT: raise EpisodeEnded('步数用尽')
        previous=n
        d,_=call(s,tool,args,out/(label+'.json'))
        st=d.get('extra',{}).get('state') or {}
        row=dict(stage=label,tool=tool,reason=(d.get('extra',{}).get('feedback') or {}).get('stop_reason') or next(find(d.get('extra',{}),'stop_reason'),None),
                 native_steps=st.get('native_steps'),ended=st.get('ended'))
        report['actions'].append(row)
        flush()
        if st.get('ended') is True or row['reason']=='native_end':
            raise EpisodeEnded(label+' 收到回合结束信号')
        p,u,width,n,ended=state(label)
        angle=2*math.acos(min(1.,abs(dot(q0,u))))
        row.update(pose=p,opening=width,native_steps=n,steps=n-previous,ended=ended,angle_rad=angle)
        if tool=='move':
            target=args['targets'][0]['pose']
            row.update(target=target,error_mm=1000*math.dist(p[:3],target[:3]))
        flush()
        print(f'{label:22} {n}/520  开度 {width:.3f}',row['reason'],round(row.get('error_mm',0),2),'mm')
        if ended or n>=LIMIT: raise EpisodeEnded(label+' 回合结束')
        if row['reason']=='stalled':
            row['stop_evidence']=next(find(d.get('extra',{}),'stop_evidence'),None)
            flush()
            for camera in CAMS:
                try: photo(label+'_stalled_'+camera,camera)
                except Exception as exc: print('停滞取图失败',exc)
            raise RuntimeError(f'{label} stalled，剩余 {LIMIT-n} 步，停止，不继续下压或释放')
        if held is not None and abs(width-held)>.09: raise RuntimeError('夹爪开度突变，可能滑落')
        if angle>.08: raise RuntimeError('腕部姿态偏差过大')
        return row
    def go(label,xyz,tol=.012,precise=False):
        # 每次仅对同一目标续走。必须正在接近且上次因步数上限停止。
        for i in range(1,7):
            before=math.dist(p[:3],xyz)
            if before<=tol and i==1 and not precise: return
            args=dict(profile='precision' if precise else 'approach',max_steps=min(24,LIMIT-n),
                      position_tolerance_m=tol,orientation_tolerance_rad=.05,
                      targets=[dict(arm='arm',pose=xyz+rpy)])
            row=act(label+'_'+str(i),'move',args)
            dist=row['error_mm']/1000
            if dist<=tol and row['angle_rad']<=.05 and row['reason'] in ('pose_reached','targets_reached'): return
            if row['reason']!='max_steps' or before-dist<.002:
                raise RuntimeError(label+' 到位失败或缺少进展，检查本段反馈')
        raise RuntimeError(label+' 超出续走次数')
    def grip(label,tool):
        act(label,tool,dict(targets=[dict(arm='arm')],steps=min(12,LIMIT-n)))
    def photo(label,camera='agentview'):
        _,imgs=call(s,'capture_scene',dict(cameras=[camera]),out/(label+'_image.json'))
        im=decode(imgs[0]);im.save(out/(label+'.png'))
        return im
    bx,by,bz=basket
    high=bz+.123
    if width<.95: grip('initial_open','release')
    for j,(x,y,z) in enumerate(lids):
        name=['tomato','soup'][j]
        if width<.90: raise RuntimeError('夹爪未打开')
        # 先高位横移再垂直降到罐顶，最后精调。
        go(name+'_above',[x,y,high],.012)
        go(name+'_near',[x,y,z+.024],.008)
        go(name+'_down',[x,y,z-.025],.005,True)
        grip(name+'_close','grasp')
        if not .55<=width<=.91 or math.dist(p[:3],[x,y,z-.025])>.012:
            raise RuntimeError(name+' 抓取反馈异常')
        held=width
        go(name+'_lift',[p[0],p[1],high],.009)
        photo(name+'_lifted')
        # 篮口两个不同落点，避免直接叠放。偏移量为此布局试验值。
        side=1 if j==0 else -1
        drop=[bx+side*.018,by+side*.030]
        release_z=bz+.060
        report[name+'_drop']=drop+[release_z]
        flush()
        go(name+'_carry',drop+[high],.010)
        go(name+'_lower',drop+[release_z],.008,True)
        photo(name+'_pre_release')
        photo(name+'_pre_release_wrist',CAMS[1])
        held=None
        grip(name+'_release','release')
        if width<.9: raise RuntimeError('释放后开度不足')
        go(name+'_withdraw',drop+[high],.012)
        photo(name+'_basket',CAMS[1])
        im=photo(name+'_final')
        if j==0:
            from PIL import ImageChops,ImageStat
            with Image.open(out/'agentview.png') as src:
                roi=(62,150,96,191)
                delta=max(ImageStat.Stat(ImageChops.difference(src.convert('RGB').crop(roi),im.crop(roi))).mean)
            report['soup_roi_delta']=delta
            flush()
            if delta>8: raise RuntimeError('汤罐区域变化较大，停止使用旧选点')
            print('第一轮已撤离，剩余',LIMIT-n,'步。开度仅作异常检测，入篮看最终评估。')
    print('两轮动作执行完成，等待 SDK 判定')

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--simulate',action='store_true',help='运行一次双罐试验，不会在两罐之间暂停')
    parser.add_argument('--reference',type=Path)
    a=parser.parse_args()
    if not a.simulate: return parser.print_help()
    ref=a.reference
    if not ref:
        matches=list(ROOT.glob('basket_j6p_u?cd/basket.json'))
        if len(matches)!=1: parser.error('请用 --reference 指定原始扫描目录')
        ref=matches[0].parent
    os.environ.update(MUJOCO_GL='egl',PYOPENGL_PLATFORM='egl',UNI_ROBOT_AGENT_CACHE_DIR='/mnt/data/cache/ura')
    from uni_robot_agent import DeploymentConfig,Session,SessionConfig,deploy
    root=ROOT.parent/'day10';root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='dual_v2_',dir=root))
    print('本轮目录',out)
    with deploy(DeploymentConfig(integration='robouse',task='libero-10-0',deploy_gpu=0)) as env:
        with Session(SessionConfig(integration='robouse',env_url=env.url,no_sam3=True,output_dir=str(out))) as s:
            try:
                lids,basket=prepare(s,out,ref)
                print('蓝橙罐',lids[1])
                execute(s,out,lids,basket)
            except EpisodeEnded as exc:
                print(exc,'，以 result.json 为准')
            except Exception as exc:
                print('本次停止',exc)
                (out/'error.txt').write_text(repr(exc))
                raise
            finally:
                result=s.finish()
                path=Path(result.session_dir)/'result.json'
                print('评估记录',path)
                if path.exists():
                    data=load(path)
                    summary={k:data.get(k) for k in ('task_success','accepted','steps','failure_category','stop_reason')}
                    print('评估结果',summary)
                    save(out/'summary.json',summary)
                print('实验目录',out)

if __name__=='__main__': main()
