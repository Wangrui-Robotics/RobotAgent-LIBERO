"""Independent SDK record checks and two-camera inference on stored pixels."""
import io
import json
import math
from collections import Counter
from zipfile import ZipFile

from .runtime import digest, require


def detect(agent, read, row):
    import numpy as np
    from PIL import Image
    calibration = json.loads(read('initial/calibration.json'))
    cameras = agent['v']['C']
    arrays = []
    for camera in cameras:
        with Image.open(io.BytesIO(read('initial/' + camera + '.png'))) as im:
            arrays.append(np.asarray(im.convert('RGB'), dtype=np.int16))
    log = {}
    result = agent['recover'](arrays, [calibration[c] for c in cameras], log)
    if row['outcome'] == 'ERROR':
        require(result['status'] != 'MATCHED' and log.get('cap_fronts') == row['live_detector']['cap_fronts'],
                '定位中止与历史不一致')
    else:
        points = agent['b']['sim']['validate'](result)
        require(len(points) == len(row['lids']) == 2 and
                all(math.dist(a, b) <= 0.00001 for a, b in zip(points, row['lids'])),
                '双罐坐标与历史不一致')
    require(bool(log.get('fallback')) == row['live_detector']['fallback'], '补充定位路径变化')
    return result['status']


def audit(root, agent, plan, replay=True):
    counts = Counter()
    views = set()
    with ZipFile(root / 'assets/results.zip') as z:
        files = z.namelist()
        require(len(files) == len(set(files)), '重复记录')
        summary = json.loads(z.read('summary.json'))
        layouts = json.loads(z.read('manifest.json'))['rows']
        require(json.loads(z.read('plan.json')) == plan and summary['model_called'] is False,
                '计划不一致')
        require(len(layouts) == len(summary['rows']) == 30, '记录不完整')
        for name, expected in summary['source_hashes'].items():
            raw = z.read('manifest.json') if name == 'manifest' else (root/'engine'/name).read_bytes()
            require(digest(raw) == expected, '评测版本不符 ' + name)
        for i, (layout, row) in enumerate(zip(layouts, summary['rows']), 1):
            n = 31000 + i
            prefix = f'seed_{n}/'
            def read(key):
                return z.read(prefix + key)
            path, = [f for f in files if f.startswith(prefix+'robouse_tools_') and f.endswith('/result.json')]
            ev = json.loads(z.read(path))
            outcome = row['outcome']
            require(ev['seed'] == n == layout['seed'] == row['seed'] and
                    ev['task_sha256'] == layout['task_sha256'] == row['expected_task_sha256'] and
                    ev['accepted'] is True and ev['task_success'] is (outcome == 'PASS') and
                    0 <= ev['steps'] == row['evaluation']['steps'] <= 520, f'SDK 核验失败 {n}')
            view = digest(b''.join(read('initial/'+k+'.png') for k in agent['v']['C']))
            require(view not in views and view == row['view_hash'], f'图像异常 {n}')
            views.add(view)
            trace = row['trace']
            require([t['step'] for t in trace] == plan['steps'][:len(trace)], f'计划轨迹异常 {n}')
            if ev['steps']:
                last = json.loads(read('metrics.json'))['actions'][-1]
                require(last['native_steps'] == ev['steps'] and len(trace) == 10, f'动作记录异常 {n}')
                if outcome == 'PASS':
                    require(last['ended'] and all(t['state']=='DONE' for t in trace), f'终止异常 {n}')
            else:
                require(outcome == 'ERROR' and trace[0]['state']=='BLOCKED', f'零步状态异常 {n}')
            status = detect(agent, read, row) if replay else '仅核验'
            counts[outcome] += 1
            print(f'[{i:02d}/30] {n}  {status:12}  历史 {outcome:5}  {ev["steps"]:3} 步', flush=True)
        require(dict(counts) == summary['counts'], '统计不符')
    print('历史任务结果', dict(counts), f'通过率 {counts["PASS"]/30:.1%}')
    print('离线双视角定位复现 30/30' if replay else '历史记录核验 30/30')
    print('CHECK PASS · 未运行仿真，未请求模型')
