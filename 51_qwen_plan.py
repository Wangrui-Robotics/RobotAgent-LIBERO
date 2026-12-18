"""Day 23-B. Fixed LIBERO task, text only. No simulator or action calls."""
import argparse, getpass, http.client, json, runpy, tempfile, time, warnings, zipfile
from pathlib import Path

ROOT=Path(__file__).resolve().parent
MODEL='qwen3.8-flash'
HOST='dashscope.aliyuncs.com'
RULES=runpy.run_path(str(ROOT/'50_plan_check.py'))
GOAL=RULES['DEMO']['goal']
PROMPT="""你是双罐仿真任务规划器。只返回一个 JSON 对象，不要解释或 Markdown。
只允许字段 goal（逐字复制任务，不加标点）和 steps（每步都是字符串数组）。禁止输出坐标和控制参数。
可用技能与参数如下，按任务所需顺序组装。
["evaluate","task"] 最后评估一次
["place",物体,"basket"] 将已复核物体投放到篮筐
["locate","both_cans"] 最先定位两罐一次
["verify_lift",物体] 每次抓取后立即检查
["review","basket"] 扫描后、抓取前复核篮口一次
["pick",物体] 抓取一个物体
["scan","basket"] 定位后扫描篮筐一次
物体参数只能为字符串 "tomato_sauce"（番茄酱罐）或 "alphabet_soup"（字母汤罐）。
按指令给出的顺序，完成一个物体的投放后再抓下一个。共十步。
任务："""+GOAL

def reject_constant(value):
    raise ValueError("不支持非有限数字")

def parse(text):
    if not isinstance(text,str) or len(text.encode())>32768:
        raise ValueError('回复为空、类型错误或过长')
    return json.loads(text,object_pairs_hook=RULES['unique'],parse_constant=reject_constant)

def request(key,report):
    data=dict(model=MODEL,messages=[dict(role='user',content=PROMPT)],
              enable_thinking=False,max_tokens=700,stream=False)
    conn=http.client.HTTPSConnection(HOST,timeout=100)
    start=time.monotonic()
    try:
        report['request_attempted']=True
        conn.request('POST','/compatible-mode/v1/chat/completions',json.dumps(data).encode(),
                     {'Authorization':'Bearer '+key,'Content-Type':'application/json'})
        response=conn.getresponse()
        report['http_status']=response.status
        raw=response.read(1000001)
        if response.status!=200 or len(raw)>1000000:
            raise ValueError('接口请求失败或响应过大，请检查 HTTP 状态、权限和配额')
        obj=json.loads(raw.decode().replace(key,'[redacted]'))
        choice=obj['choices'][0]
        report.update(returned_model=obj.get('model'),usage=obj.get('usage'),finish_reason=choice.get('finish_reason'))
        if choice.get('finish_reason')!='stop':
            raise ValueError('模型回复未正常结束')
        return choice['message']['content']
    finally:
        conn.close()
        report['elapsed_s']=round(time.monotonic()-start,2)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--send',action='store_true',help='确认后仅发送一次文本请求')
    args=ap.parse_args()
    validate=RULES['validate']
    if validate(parse(json.dumps(RULES['DEMO']))) or not validate({'goal':GOAL,'steps':[]}):
        raise SystemExit('本地验证器自检失败')
    print('离线预检通过，任务',GOAL)
    if not args.send:
        print('未调用模型，未执行动作')
        return 0
    print('仅向北京百炼发送上述任务及技能规则，模型',MODEL,'一次请求，可能计费')
    if input('输入 RUN 继续，其他输入取消 > ').strip()!='RUN':
        print('已取消')
        return 0
    with warnings.catch_warnings():
        warnings.simplefilter('error',getpass.GetPassWarning)
        key=getpass.getpass('粘贴北京 API Key 后回车，输入不显示 > ').strip()
    if not key.startswith('sk-') or not key.isascii() or not key.isprintable() or ' ' in key:
        raise SystemExit('密钥格式异常，未发送')
    out=Path(tempfile.mkdtemp(prefix='day23b_',dir=ROOT))
    report=dict(model=MODEL,goal=GOAL,execution=False,request_attempted=False,status='ERROR')
    try:
        text=request(key,report)
        if isinstance(text,str) and len(text.encode())<=32768:
            (out/'reply.txt').write_text(text,encoding='utf8')
        report['status']='REJECT'
        plan=parse(text)
        reason=validate(plan)
        if reason:
            report['reason']=reason
        else:
            (out/'plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2),encoding='utf8')
            report['status']='PASS'
            for i,step in enumerate(plan['steps'],1):print(i,*step)
    except (ValueError,KeyError,TypeError,IndexError,RecursionError,OSError,http.client.HTTPException) as e:
        report['reason']=str(e).replace(key,'[redacted]')[:180] if isinstance(e,ValueError) else type(e).__name__
    dest=out.with_suffix('.zip')
    (out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
    with zipfile.ZipFile(dest,'w',zipfile.ZIP_DEFLATED) as z:
        for f in out.iterdir():
            if f.name in ('report.json','reply.txt','plan.json'):z.write(f,f.name)
    print('规划检查',report['status'],report.get('reason',''),'HTTP',report.get('http_status'))
    print('未启动仿真。报告包',dest)
    return 0 if report['status']=='PASS' else 1

if __name__=='__main__':
    raise SystemExit(main())
