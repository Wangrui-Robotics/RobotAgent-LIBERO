"""Explicit single-layout simulation, isolated from the original benchmark."""
import json
from pathlib import Path
import runpy
import tempfile

from .runtime import require, digest


def simulate(root, agent, skills, index, project):
    api = runpy.run_path(str(root / 'engine/85_unseen_eval.py'))
    layouts = project.resolve() / 'day31b_48feu6q9'
    manifest = layouts / 'manifest.json'
    require(manifest.is_file(), f'缺少服务器原始布局目录 {layouts}')
    require(digest(manifest.read_bytes()) == api['MANIFEST'], '布局清单与冻结版本不符')
    layout = json.loads(manifest.read_text())['rows'][index-1]
    seed = layout['seed']
    task = layouts / f'layout_{index:02d}' / 'libero-10-0'
    require(task.resolve() == task and (task/'verifier').exists() and
            digest((task/'task.md').read_bytes()) == layout['task_sha256'], '任务副本校验失败')
    import uni_robot_agent as sdk
    out = Path(tempfile.mkdtemp(prefix='day32_demo_', dir=project.resolve()))
    print('新仿真目录', out, 'Seed', seed, flush=True)
    row = agent['run'](seed, out, task, skills, sdk)
    row.update(layout=index, expected_task_sha256=layout['task_sha256'])
    report = out / 'demo.json'
    try:
        if not row.get('evaluation'):
            raise RuntimeError(row.get('error') or '未取得评估结果')
        api['audit'](out, row, layout)
    finally:
        report.write_text(json.dumps(row, indent=2, ensure_ascii=False), encoding='utf8')
        print('演示报告', report)
    print(row['outcome'], row.get('error') or row['evaluation'])
    return 0 if row['outcome']=='PASS' else 1
