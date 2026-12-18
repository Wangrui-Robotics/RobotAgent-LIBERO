"""Day 16-A. Offline only. No actions, no API, no historical camera fallback."""
import runpy, json, hashlib, argparse, tempfile, zipfile, types
from pathlib import Path
import numpy as np
from PIL import Image

home=Path(__file__).resolve().parent
cv=runpy.run_path(str(home/'13_auto_localization.py'))
old=cv['candidates']
soup=cv['NAMES'][1]

def candidates(a,wrist):
    hits=old(a,wrist)
    if wrist or any(h['name']==soup for h in hits):
        return hits
    for pts in cv['components']((np.ptp(a,axis=2)<25)&(a.min(2)>55)):
        top,left=pts.min(0); bottom,right=pts.max(0)
        h,w=bottom-top+1,right-left+1
        if not (19<=w<=40 and .39<=h/w<=.8 and .52<=len(pts)/(h*w)<=.94):
            continue
        y,x=np.rint(pts.mean(0)).astype(int).tolist()
        if any(t['pixel']==[y,x] for t in hits): continue
        band=a[bottom+1:bottom+6,max(0,x-w//3):x+w//3+1]
        if band.shape[:2]!=(5,2*(w//3)+1):continue
        r,g,b=band.transpose(2,0,1)
        blue=(b>r+17)&(b>g+12)
        strong=blue.mean(1)>=.8
        if blue.mean()>=.45 and (strong[:-1]&strong[1:]).any():
            hits.append(dict(name=soup,pixel=[y,x],band_blue=float(blue.mean())))
    return hits

original=cv['detect']
detect=types.FunctionType(original.__code__,dict(original.__globals__,candidates=candidates))

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('directory',type=Path)
    root=ap.parse_args().directory.resolve()
    meta=json.loads((root/'report.json').read_text())
    rows=[]
    for sample in meta['samples']:
        i=sample['seed']
        row={'seed':i,'status':'ERROR'}
        rows.append(row)
        try:
            d=root/f'seed_{i}'
            ims=[Image.open(d/(c+'.png')).convert('RGB') for c in cv['CAMS']]
            if any(im.size!=(320,320) for im in ims): raise ValueError('unexpected size')
            digest=hashlib.sha256(b''.join(im.tobytes() for im in ims)).hexdigest()
            if digest!=sample['rgb_hash']:raise ValueError('RGB hash mismatch')
            extra=json.loads((d/'capture.json').read_text())['response']['extra']
            cams=[extra['camera_calibration'][c] for c in cv['CAMS']]
            if any(c['image_size']!=[320,320] or c['calibration']['status']!='valid' for c in cams):
                raise ValueError('invalid calibration')
            images=[np.array(im,dtype=np.int16) for im in ims]
            before=original(images,cams)
            if before['status']!=sample['status'] or {k:v['pixels'] for k,v in before['targets'].items()}!={k:v['pixels'] for k,v in sample['targets'].items()} or any(not np.allclose(v['point_xyz'],sample['targets'][k]['point_xyz'],atol=1e-7,rtol=0) for k,v in before['targets'].items()):
                raise ValueError('baseline differs; check calibration and code')
            after=detect(images,cams)
            row.update(before=before['status'],status=after['status'],reason=after.get('reason'),
                       targets=after['targets'],front=after['candidates'][0])
            print(i,row['before'],'->',row['status'],row['reason'] or '')
        except Exception as e:
            row['error']=str(e)
            print(i,'ERROR',str(e))
    out=Path(tempfile.mkdtemp(prefix='day16a_',dir=home))
    report=out/'report.json'
    report.write_text(json.dumps(rows,ensure_ascii=False,indent=2))
    dest=out.with_suffix('.zip')
    with zipfile.ZipFile(dest,'w',zipfile.ZIP_DEFLATED) as z:
        z.write(report,'report.json')
        for row in rows:
            k='seed_'+str(row['seed'])
            path=root/k/'capture.json'
            if path.exists():
                try:
                    c=json.loads(path.read_text())['response']['extra']['camera_calibration']
                    z.writestr(k+'/calibration.json',json.dumps({n:c[n] for n in cv['CAMS']}))
                except (KeyError,ValueError,TypeError):pass
    print('双罐匹配',sum(r['status']=='MATCHED' for r in rows),'/',len(rows),'报告包',dest)
if __name__=='__main__':main()
