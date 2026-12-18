"""Day 12 · 只读取 LIBERO V3 记录，离线检测。无模型调用、无机械臂指令。
需要 numpy、Pillow。使用已标定的 320x320 原始 RGB 双视图。
"""
import argparse,base64,io,json,math,tempfile,zipfile,hashlib
from pathlib import Path
import numpy as np
from PIL import Image

CAMS=('agentview','robot0_eye_in_hand')
NAMES=('tomato_sauce','alphabet_soup')
HERE=Path(__file__).resolve().parent

def components(mask):
    mask=mask.copy()
    for y,x in zip(*np.where(mask)):
        if not mask[y,x]: continue
        mask[y,x]=0
        group=[(int(y),int(x))]
        for i,j in group:
            for a,b in ((i+1,j),(i-1,j),(i,j+1),(i,j-1)):
                if 0<=a<len(mask) and 0<=b<mask.shape[1] and mask[a,b]:
                    mask[a,b]=0
                    group.append((a,b))
        if len(group)>=130: yield np.array(group)

def candidates(a,wrist):
    silver=(np.ptp(a,axis=2)<25)&(a.min(2)>55)
    hits=[]
    for pts in components(silver):
        top,left=pts.min(0);bottom,right=pts.max(0)
        h,w=bottom-top+1,right-left+1
        if not .52<=len(pts)/(h*w)<=.94:continue
        if wrist:
            if not (30<=w<=65 and .72<=h/w<=1.28):continue
        elif not (19<=w<=40 and .39<=h/w<=.8):continue
        y,x=np.rint(pts.mean(0)).astype(int).tolist()
        item={'pixel':[y,x],'box':[int(v) for v in (top,left,bottom,right)]}
        if not wrist:
            roi=a[bottom+1:bottom+1+int(w*.88),max(0,x-w//3):x+w//3+1]
            if not roi.size: continue
            r,g,b=roi.transpose(2,0,1)
            red=float(np.mean((r>g+24)&(r>b+22)))
            green=float(np.mean((g>r+16)&(g>b+12)))
            blue=float(np.mean((b>r+17)&(b>g+12)))
            item['color_fractions']=[red,green,blue]
            if red>.11 and green>.07 and blue<.12: item['name']=NAMES[0]
            elif blue>.24 and green<.10: item['name']=NAMES[1]
            else:continue
        hits.append(item)
    return hits

def geometry(cams,pair):
    rays=[]
    for c,(y,x) in zip(cams,pair):
        T=np.array(c['T_world_from_optical'])
        direction=T[:3,:3]@np.linalg.solve(c['intrinsic_K'],[x,y,1.])
        rays.append((T[:3,3],direction/np.linalg.norm(direction)))
    (a,d),(b,e)=rays
    u,v=np.linalg.lstsq(np.column_stack([d,-e]),b-a,rcond=None)[0]
    if min(u,v)<=0:return None
    angle=math.degrees(math.acos(float(np.clip(d@e,-1,1))))
    if not 10<=angle<=170:return None
    p=(a+u*d+b+v*e)/2
    errs=[]
    for c,pix in zip(cams,pair):
        T=np.array(c['T_world_from_optical'])
        vec=c['intrinsic_K']@(T[:3,:3].T@(p-T[:3,3]))
        if vec[2]<=0:return None
        errs.append(float(np.linalg.norm((vec[:2]/vec[2])[::-1]-pix)))
    if not np.isfinite(p).all() or not np.isfinite(errs).all() or max(errs)>3:return None
    return dict(point_xyz=p.tolist(),reprojection_errors_px=errs,ray_angle_deg=angle)

def detect(images,cams):
    front,wrist=[candidates(im,i==1) for i,im in enumerate(images)]
    ans=dict(status='REOBSERVE',candidates=[front,wrist],targets={})
    used=set()
    for name in NAMES:
        src=[f for f in front if f['name']==name]
        if len(src)!=1:
            ans['reason']=name+' 外部视角颜色候选不唯一';return ans
        ok=[]
        for idx,w in enumerate(wrist):
            pair=[src[0]['pixel'],w['pixel']]
            g=geometry(cams,pair)
            if g:ok.append((idx,dict(pixels=pair,**g)))
        if len(ok)!=1 or ok[0][0] in used:
            ans['reason']=name+' 双视角匹配缺失或有歧义';return ans
        idx,result=ok[0];used.add(idx);ans['targets'][name]=result
    ans['status']='MATCHED'
    return ans

def evaluate(result,cams):
    # 仅在检测结束后读取人工点，绝不用于检测或候选筛选。
    ref={'tomato_sauce':[[160,180],[231,126]],'alphabet_soup':[[162,80],[226,282]]}
    for name,t in result['targets'].items():
        point=geometry(cams,ref[name])
        t['reference']=ref[name]
        t['pixel_errors']=[math.dist(p,q) for p,q in zip(t['pixels'],ref[name])]
        if point:t['reference_difference_mm']=1000*math.dist(point['point_xyz'],t['point_xyz'])

def html(result,raw):
    blocks=[]
    for i,c in enumerate(CAMS):
        marks=''
        for j,(name,t) in enumerate(result['targets'].items()):
            y,x=t['pixels'][i];color=['#ff684c','#60dbff'][NAMES.index(name)]
            marks+=f'<circle cx="{x+.5}" cy="{y+.5}" r="10" fill="none" stroke="{color}" stroke-width="1.5"/><circle cx="{x+.5}" cy="{y+.5}" r="1.4" fill="{color}"/><text x="{x}" y="{y-15}" fill="white" stroke="#111" stroke-width="2" paint-order="stroke" text-anchor="middle" font-size="9">{["番茄罐","字母汤"][NAMES.index(name)]}</text>'
            if 'reference' in t:
                yy,xx=t['reference'][i];marks+=f'<path d="M{xx-3.5} {yy+.5}h8 M{xx+.5} {yy-3.5}v8" stroke="white" stroke-width=".65"/>'
        img=base64.b64encode(raw[i]).decode()
        blocks.append(f'<section><h3>{c}</h3><svg viewBox="0 0 320 320"><image href="data:image/png;base64,{img}" width="320" height="320"/>{marks}</svg></section>')
    rows=''
    for name,t in result['targets'].items():
        err=' / '.join(f'{v:.2f}' for v in t.get('pixel_errors',[])) or '—'
        delta=round(t['reference_difference_mm'],2) if 'reference_difference_mm' in t else '—'
        rows+=f"<tr><td>{name}</td><td>{t['pixels'][0]}</td><td>{t['pixels'][1]}</td><td>{err}</td><td>{delta}</td></tr>"
    return """<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width, initial-scale=1">
<title>Day 12 · 双视角罐盖定位</title><style>body{background:#101c2a;color:#eef6ff;font:16px/1.6 system-ui;margin:4% auto;width:93%;max-width:1050px}small{color:#70e6d5}main{display:grid;grid-template-columns:1fr 1fr;gap:2%}table{width:100%;text-align:left;border-collapse:collapse}th,td{border-bottom:1px solid #405365;padding:10px}div{overflow:auto}svg{width:100%}p{color:#bfccdf}@media(max-width:690px){main{display:block}}</style>""" + f"""<small>DAY 12　/　LIBERO　·　{result['status']}</small><h1>双视角罐盖定位</h1><p>彩色圆圈标出检测位置，白色十字标出已有的人工参考点（如有）。坐标顺序为 [行, 列]。</p><main>{''.join(blocks)}</main><div><table><tr><th>目标</th><th>外部相机</th><th>手腕相机</th><th>像素差 A / B</th><th>三维差 mm</th></tr>{rows}</table></div><p>{result.get('reason','')} 三维差指两组选点在相同标定下的结果差异，绝对精度尚未测量。阈值根据本帧调试，尚未测试新布局。</p>"""

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input',type=Path,default=HERE/'dual_v3_jv2s6d1z_debug.zip')
    ap.add_argument('--out',type=Path,default=HERE)
    a=ap.parse_args()
    src=a.input
    if not src.exists() and src==HERE/'dual_v3_jv2s6d1z_debug.zip':
        src=Path('/mnt/data/experiments/day10/dual_v3_jv2s6d1z')
    if not src.exists():ap.error('请用 --input 指定含双相机原图和 capture.json 的 V3 ZIP 或目录')
    names=['agentview.png','robot0_eye_in_hand.png','capture.json']
    if src.is_dir():raw=[(src/f).read_bytes() for f in names]
    else:
        with zipfile.ZipFile(src) as z:
            if any(z.getinfo(k).file_size>8_000_000 for k in names):ap.error('输入文件过大')
            raw=[z.read(k) for k in names]
    images=[]
    for blob in raw[:2]:
        with Image.open(io.BytesIO(blob)) as im:
            if im.size!=(320,320) or im.format!='PNG':ap.error('请使用原始 320×320 PNG')
            images.append(np.array(im.convert('RGB'),dtype=np.int16))
    extra=json.loads(raw[2])['response']['extra']
    cams=[extra['camera_calibration'][k] for k in CAMS]
    if any(c['calibration']['status']!='valid' or c['image_size']!=[320,320] for c in cams):ap.error('无效标定')
    result=detect(images,cams)
    result['image_hash']=hashlib.sha256(raw[0]+raw[1]).hexdigest()
    result['snapshot_id']=extra.get('snapshot_id')
    if result['image_hash']=='b103604fc17ccb004cc5a86cfd20ff588b3678011266945b357dd62f3b4712a2':evaluate(result,cams)
    a.out.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='day12_',dir=a.out))
    (out/'localization.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
    (out/'localization.html').write_text(html(result,raw),encoding='utf8')
    print(result['status'],result.get('reason',''))
    for k,t in result['targets'].items():print(k,t['pixels'],'XYZ(m)',np.round(t['point_xyz'],5),'人工像素差',t.get('pixel_errors','无参考'))
    print('结果目录',out)

if __name__=='__main__':main()
