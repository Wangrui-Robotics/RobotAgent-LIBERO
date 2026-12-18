"""Day 10 LIBERO 仿真。与 11_dual_pick_v2.py 放在同一目录，原文件保持不变。"""
import argparse
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

ROOT = Path('/mnt/data/experiments/day10')
HERE = Path(__file__).resolve().parent

def build(src):
    def change(old,new):
        nonlocal src
        if src.count(old)!=1:
            raise ValueError('V2 版本不匹配，未启动仿真。请使用原版 11_dual_pick_v2.py')
        src=src.replace(old,new)
    change("prefix='dual_v2_'","prefix='dual_v3_'")
    change('        release_z=bz+.060','        release_z=high')
    change("        go(name+'_lower',drop+[release_z],.008,True)", """        dx,dy,dz=[1000*(p[i]-t) for i,t in enumerate(drop+[release_z])]
        check=dict(offset_mm=[dx,dy,dz],opening=width,height_above_rim_mm=(p[2]-bz)*1000)
        report[name+'_release_check']=check
        flush()
        print(name,'投放前检查',check)
        if not (math.hypot(dx,dy)<=10 and abs(dz)<=10 and .55<=width<=.91 and abs(width-held)<=.09):
            raise RuntimeError('未对齐投放点或开度异常，停止')""")
    change("        go(name+'_withdraw',drop+[high],.012)", """        if LIMIT-n>=6:
            act(name+'_settle','hold',{'steps':6})""")
    change("    print('本轮目录',out)", """    print('本轮目录',out)
    Path(__file__).with_name('run.txt').write_text(str(out))""")
    compile(src,'dual_v3','exec')
    return src

def pack(folder,dest):
    dst=dest/(folder.name+'_debug.zip')
    with zipfile.ZipFile(dst,'w',compression=zipfile.ZIP_DEFLATED) as z:
        for f in sorted(folder.iterdir()):
            if f.is_file() and f.suffix in ('.png','.json','.txt'):
                z.write(f,f.name)
    print('本轮诊断包',dst)

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--simulate',action='store_true')
    ap.add_argument('--reference',type=Path)
    a=ap.parse_args()
    v2=HERE/'11_dual_pick_v2.py'
    if not v2.is_file(): ap.error('请保留同目录的 11_dual_pick_v2.py')
    try: src=build(v2.read_text(encoding='utf-8-sig'))
    except (ValueError,SyntaxError) as e: ap.error(str(e))
    print('V2 代码结构检查通过。V3 仅用于固定布局仿真，直接从搬运高度试放。',flush=True)
    if not a.simulate: return
    with tempfile.TemporaryDirectory(dir=HERE) as td:
        f=Path(td)/'trial.py'
        f.write_text(src,encoding='utf8')
        cmd=[sys.executable,'-u',str(f),'--simulate']
        if a.reference: cmd.extend(['--reference',str(a.reference)])
        try:
            rc=subprocess.run(cmd).returncode
        finally:
            record=f.with_name('run.txt')
            if record.is_file():
                out=Path(record.read_text()).resolve()
                if out.parent==ROOT and out.name.startswith('dual_v3_') and out.is_dir():
                    pack(out,HERE)
        if rc: sys.exit(rc)

if __name__=='__main__': main()
