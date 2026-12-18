"""Day 23-A. Offline plan validation for the fixed dual-can LIBERO controller.
No model, network, simulation or robot calls. PASS means plan validity only.
"""
from pathlib import Path
import argparse, json, tempfile, zipfile

H = Path(__file__).resolve().parent
EXPECTED = [
    ["locate", "both_cans"], ["scan", "basket"], ["review", "basket"],
    ["pick", "tomato_sauce"], ["verify_lift", "tomato_sauce"],
    ["place", "tomato_sauce", "basket"],
    ["pick", "alphabet_soup"], ["verify_lift", "alphabet_soup"],
    ["place", "alphabet_soup", "basket"], ["evaluate", "task"]
]
DEMO = {"goal": "将番茄酱罐和字母汤罐依次放入篮筐", "steps": EXPECTED}

def validate(plan):
    if not isinstance(plan, dict) or set(plan) != {"goal","steps"}:
        return "只能提供 goal 和 steps"
    if plan["goal"] != DEMO["goal"]:
        return "目标不属于本轮固定任务"
    steps = plan["steps"]
    if not isinstance(steps,list) or len(steps)!=len(EXPECTED):
        return "步骤缺失或重复"
    for i,(actual,expected) in enumerate(zip(steps,EXPECTED),1):
        if actual != expected:
            return f"第 {i} 步与控制器顺序或参数不符"
    return None

def unique(pairs):
    d={}
    for k,v in pairs:
        if k in d: raise ValueError("重复字段 "+k)
        d[k]=v
    return d

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan",type=Path,help="可选，本地 UTF-8 JSON 文件")
    args=parser.parse_args()
    out=Path(tempfile.mkdtemp(prefix="day23a_",dir=H))
    cases={"标准流程": DEMO,
           "缺少篮口复核":dict(DEMO,steps=EXPECTED[:2]+EXPECTED[3:]),
           "跳过提升检查":dict(DEMO,steps=EXPECTED[:4]+EXPECTED[5:]),
           "错误目标":dict(DEMO,steps=EXPECTED[:3]+[["pick","milk"]]+EXPECTED[4:]),
           "颠倒顺序":dict(DEMO,steps=EXPECTED[:3]+EXPECTED[6:9]+EXPECTED[3:6]+EXPECTED[9:]),
           "额外控制参数":dict(DEMO,xyz=[0,0,0]),
           "错误容器":dict(DEMO,steps=EXPECTED[:5]+[["place","tomato_sauce","table"]]+EXPECTED[6:])}
    results=[]
    for name,p in cases.items():
        reason=validate(p)
        ok=(reason is None)==(name=="标准流程")
        results.append(dict(case=name,passed=ok,reason=reason))
        print(name,"通过" if reason is None else "拒绝",reason or "")
    passed=all(x["passed"] for x in results)
    report=dict(self_test=passed,tests=results,execution=False,model_called=False)
    reason=None
    if args.plan:
        try:
            if args.plan.stat().st_size>32768:raise ValueError("计划过大")
            plan=json.loads(args.plan.read_text(encoding="utf-8-sig"),object_pairs_hook=unique)
            reason=validate(plan)
        except (ValueError,OSError,RecursionError) as exc:
            reason=str(exc)
        report["candidate"]={"valid":reason is None,"reason":reason}
        print("外部计划",reason or "结构检查通过")
    with zipfile.ZipFile(out.with_suffix(".zip"),"w",zipfile.ZIP_DEFLATED) as z:
        for name,obj in [("example_plan.json",DEMO),("report.json",report)]:
            f=out/name
            f.write_text(json.dumps(obj,ensure_ascii=False,indent=2),encoding="utf8")
            z.write(f,name)
    print("自测通过",sum(x["passed"] for x in results),"/",len(results))
    print("报告包",out.with_suffix(".zip"))
    return 0 if passed and reason is None else 1

if __name__=="__main__":
    raise SystemExit(main())
