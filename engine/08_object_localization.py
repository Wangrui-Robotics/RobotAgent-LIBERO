"""LIBERO 仿真双视角选点。无模型请求，无运动命令。"""
import os, json, base64, io, tempfile, threading, argparse, secrets
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from PIL import Image

CAMS = ('agentview','robot0_eye_in_hand')
ROOT = Path('/mnt/data/experiments/day07')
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

PAGE="""<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>LIBERO · 双视角定位</title><style>
body{margin:4vh auto;width:94%;max-width:1340px;background:#101b2c;color:#edf6ff;font:16px/1.6 system-ui}
main{display:grid;grid-template-columns:1fr 1fr;gap:2%}figure{margin:0;min-width:0}canvas{width:100%;cursor:crosshair;image-rendering:pixelated}
small,output{color:#64e8dc}input,button{background:#243752;color:white;border:1px solid #536d87;border-radius:6px;font:18px monospace;padding:10px}button{cursor:pointer}p{color:#c1d5e9}
</style><small>DAY 07 / LIBERO · @TAG@</small><h2>同一罐盖，两个视角</h2>
<p>先找红绿罐。点击两张图中同一罐盖的中心，可重复点击修正。手腕画面的左右可能相反。看不清对应关系时请跳过。</p>
<main></main><p>复制下方整行到正在等待的终端，按回车。换目标前请点清空。</p>
<input readonly size="26" placeholder="等待两次选点"><button>清空</button>
<script>
const pts=[null,null], redraw=[], field=document.querySelector('input');
@IMAGES@.forEach(([name,url],i)=>{
 const f=document.createElement('figure');document.querySelector('main').append(f);
 f.innerHTML=name+' · <output>未选</output><canvas></canvas>';
 const c=f.querySelector('canvas'),g=c.getContext('2d'),im=new Image();
 redraw[i]=()=>{if(!im.naturalWidth)return;g.drawImage(im,0,0);
 let p=pts[i];f.querySelector('output').textContent=p?'行 '+p[0]+' 列 '+p[1]:'未选';
 if(p){g.beginPath();g.arc(p[1]+.5,p[0]+.5,5,0,2*Math.PI);g.strokeStyle='#00ffff';g.lineWidth=1;g.stroke()}
 field.value=pts.every(Boolean)?'@TAG@ '+pts.flat().join(' '):''};
 im.onload=()=>{c.width=im.width;c.height=im.height;redraw[i]()};im.src=url;
 c.onclick=e=>{let b=c.getBoundingClientRect();pts[i]=[Math.floor((e.clientY-b.top)*c.height/b.height),Math.floor((e.clientX-b.left)*c.width/b.width)];redraw[i]()};
});
field.onclick=()=>field.select();document.querySelector('button').onclick=()=>{pts.fill(null);redraw.forEach(fn=>fn())}
</script></html>"""

def page(images,tag):
    items=[]
    for c,im in zip(CAMS,images):
        stream=io.BytesIO()
        im.save(stream,format='PNG')
        items.append([c,'data:image/png;base64,'+base64.b64encode(stream.getvalue()).decode()])
    return PAGE.replace('@TAG@',tag).replace('@IMAGES@',json.dumps(items)).encode()

def request(line,tag,sid,images):
    parts=line.split()
    if len(parts)!=5 or parts[0]!=tag: raise ValueError('请复制本次网页的整行，包括开头编号')
    numbers=list(map(int,parts[1:]))
    obs=[]
    for i,(c,im) in enumerate(zip(CAMS,images)):
        row,col=numbers[2*i:2*i+2]
        if not (0<=row<im.height and 0<=col<im.width): raise ValueError('像素越界')
        obs.append(dict(camera=c,pixel=[row,col]))
    if len(obs)!=2: raise ValueError('需要两幅图')
    return dict(method='triangulate',snapshot_id=sid,observations=obs)

def run(s,out,port):
    sid,images=capture(s,out)
    tag=secrets.token_hex(3)
    body=page(images,tag)
    (out/'pick.html').write_bytes(body)
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path!='/': return self.send_error(404)
            self.send_response(200)
            self.send_header('Content-Type','text/html; charset=utf-8')
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            self.wfile.write(body)
        def log_message(self,*args): pass
    try: server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
    except OSError:
        print('端口不可用，可下载本次 pick.html 在本机浏览器打开')
        server=None
    if server:
        threading.Thread(target=server.serve_forever,daemon=True).start()
        print(f'打开 http://127.0.0.1:{server.server_port}/  核对页面编号 {tag}')
    print('快照',sid,'。跳过输入 s，结束输入 q。')
    try:
        for name,label in [('tomato_sauce','红绿罐'),('alphabet_soup','蓝橙罐')]:
            for attempt in range(1,101):
                line=input(label+' · 粘贴网页整行 > ').strip()
                if line=='q': return
                if line=='s': break
                try: args=request(line,tag,sid,images)
                except ValueError as e: print(e); continue
                file=out/f'{name}_{attempt}.json'
                try: data,_=call(s,'locate',args,file)
                except RuntimeError as e: print(e);continue
                geom=next((g for g in find(data,'geometry') if isinstance(g,dict) and 'valid' in g),None)
                if geom is None:
                    print('无法解析几何反馈，请检查',file);return
                print('geometry',json.dumps(geom,ensure_ascii=False,default=str))
                if geom['valid'] is not True:
                    print('几何无效，请重新选点或输入 s');continue
                point=geom.get('point_xyz')
                if point is None: point=next(find(data,'point_xyz'),None)
                if point is None: print('未解析到坐标，请检查',file);return
                print(label,'罐盖估计 point_xyz',point,'，仍需核实身份与对应点。')
                choice=input('按回车保存候选，输入 r 重选，s 跳过，q 退出 > ').strip()
                if choice=='q': return
                if choice=='s': break
                if choice: continue
                save(out/(name+'_candidate.json'),dict(source=file.name,request=args,geometry=geom,point_xyz=point,identity_verified=False))
                break
    finally:
        if server: server.shutdown();server.server_close()

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--port',type=int,default=8765)
    port=p.parse_args().port
    os.environ.update(MUJOCO_GL='egl',PYOPENGL_PLATFORM='egl',UNI_ROBOT_AGENT_CACHE_DIR='/mnt/data/cache/ura')
    from uni_robot_agent import DeploymentConfig,Session,SessionConfig,deploy
    ROOT.mkdir(exist_ok=True,parents=True)
    out=Path(tempfile.mkdtemp(prefix='loc_',dir=ROOT))
    print('实验目录',out)
    with deploy(DeploymentConfig(integration='robouse',task='libero-10-0',deploy_gpu=0)) as env:
        with Session(SessionConfig(integration='robouse',env_url=env.url,no_sam3=True,output_dir=str(out))) as s:
            run(s,out,port)
            s.finish()
    print('本次仅定位，结果目录',out)

if __name__=='__main__': main()
