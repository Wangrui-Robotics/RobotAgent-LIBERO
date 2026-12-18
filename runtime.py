"""Load the pinned controller and the validated plan without contacting a model."""
import hashlib
import json
import runpy
from pathlib import Path


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def load(root):
    for name, expected in json.loads((root / 'lock.json').read_text()).items():
        require(digest((root / name).read_bytes()) == expected, '文件校验失败 ' + name)
    source = root / 'engine'
    policy = runpy.run_path(str(source / '77_agent_eval.py'))
    plan, skills = policy['b']['batch']['load'](root / 'assets/plan.zip')
    agent = policy['g']
    agent['d']['controller']()
    agent['policy']['make_trial']({}, {})
    print('控制器与固定计划加载通过 ·', plan['goal'], flush=True)
    return agent, plan, skills
