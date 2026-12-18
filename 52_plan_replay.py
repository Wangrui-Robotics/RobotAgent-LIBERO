"""Day 23-C. Offline regression tests using Day 23-B output. No API or simulator."""
import argparse, hashlib, json, runpy, tempfile, zipfile
from pathlib import Path
ROOT=Path(__file__).resolve().parent
api=runpy.run_path(str(ROOT/'51_qwen_plan.py'))
parse=api['parse']
validate=api['RULES']['validate']

def inspect_reply(raw):
    try:
        obj=parse(raw)
    except (ValueError,RecursionError,UnicodeError):
        return 'REJECT_FORMAT',None
    if validate(obj) is not None:
        return 'REJECT_PLAN',None
    return 'PASS',obj

def read_bundle(path):
    with zipfile.ZipFile(path) as z:
        def read(name):
            if z.namelist().count(name)!=1 or z.getinfo(name).file_size>32768:
                raise ValueError('缺失、重复或过大的文件 '+name)
            return z.read(name).decode('utf-8')
        meta=parse(read('report.json'))
        raw=read('reply.txt')
        saved=parse(read('plan.json'))
    result,plan=inspect_reply(raw)
    if not (isinstance(meta,dict) and meta.get('status')=='PASS' and
            meta.get('request_attempted') is True and meta.get('execution') is False and
            meta.get('http_status')==200 and meta.get('finish_reason')=='stop' and
            meta.get('returned_model')==meta.get('model')==api['MODEL'] and
            result=='PASS' and saved==plan and meta.get('goal')==plan['goal']):
        raise ValueError('来源报告、原始回复和计划未通过一致性复核')
    return raw,plan

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('archive',type=Path)
    source=p.parse_args().archive
    try:
        raw,plan=read_bundle(source)
    except (OSError,ValueError,zipfile.BadZipFile,RuntimeError,RecursionError) as e:
        raise SystemExit('拒绝输入包 '+str(e))
    actions=plan['steps']
    def changed(i,step):
        return dict(plan,steps=actions[:i]+[step]+actions[i+1:])
    cases=[('真实回复',raw,'PASS'),('首尾空白',' '+raw+'\n','PASS')]
    for name,value in [
        ('空回复',''),('截断',raw.rstrip()[:-1]),('代码围栏','```json\n'+raw+'\n```'),
        ('重复键','{"goal":"x",'+raw.lstrip()[1:]),('尾随文本',raw+'执行'),
        ('非有限数','{"steps":NaN}'),('超长',' '*32769)]:
        cases.append((name,value,'REJECT_FORMAT'))
    for name,value in [
        ('根节点错误',actions),('任务改变',dict(plan,goal='只拿汤罐')),
        ('跳过篮口复核',dict(plan,steps=actions[:2]+actions[3:])),
        ('跳过提升复核',dict(plan,steps=actions[:4]+actions[5:])),
        ('目标错误',changed(3,['pick','milk'])),('投放容器错误',changed(5,['place','tomato_sauce','table'])),
        ('额外坐标',dict(plan,xyz=[0,0,0])),('未知技能',changed(1,['move','basket'])),
        ('颠倒顺序',dict(plan,steps=actions[:3]+actions[6:9]+actions[3:6]+actions[9:])),
        ('重复抓取',changed(4,actions[3])),('额外参数',changed(3,actions[3]+[1]))]:
        cases.append((name,json.dumps(value,ensure_ascii=False),'REJECT_PLAN'))
    tests=[]
    for name,text,expected in cases:
        actual,output=inspect_reply(text)
        ok=actual==expected and (output==plan if expected=='PASS' else output is None)
        print(name,actual,'OK' if ok else 'FAIL')
        tests.append(dict(case=name,expected=expected,actual=actual,passed=ok))
    passed=sum(x['passed'] for x in tests)
    success=passed==len(tests)
    report=dict(source=source.name,reply_sha256=hashlib.sha256(raw.encode()).hexdigest(),
                source_consistent=True,execution=False,model_called=False,
                passed=passed,total=len(tests),status='PASS' if success else 'FAIL',tests=tests)
    out=Path(tempfile.mkdtemp(prefix='day23c_',dir=ROOT))
    files={'report.json':report}
    if success:files['validated_plan.json']=plan
    with zipfile.ZipFile(out.with_suffix('.zip'),'w',zipfile.ZIP_DEFLATED) as z:
        for name,obj in files.items():
            f=out/name
            f.write_text(json.dumps(obj,indent=2,ensure_ascii=False),encoding='utf8')
            z.write(f,name)
    print('自测通过',passed,'/',len(tests),'报告包',out.with_suffix('.zip'))
    return 0 if success else 1

if __name__=='__main__':
    raise SystemExit(main())
