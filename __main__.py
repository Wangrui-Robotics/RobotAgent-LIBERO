"""RobotAgent · 双罐入篮。默认离线复现历史定位与核验结果。"""
import argparse
from contextlib import contextmanager
from pathlib import Path
import sys
import tempfile
import zipfile

from robotagent.runtime import load
from robotagent.replay import audit
from robotagent.demo import simulate


@contextmanager
def materialize():
    source = Path(__file__).resolve().parent
    if source.is_dir():
        yield source
        return
    with tempfile.TemporaryDirectory(prefix='robotagent_') as folder:
        with zipfile.ZipFile(source) as archive:
            for key in archive.namelist():
                if key.startswith(('engine/', 'assets/')) or key == 'lock.json':
                    archive.extract(key, folder)
        yield Path(folder)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', nargs='?', choices=['check','audit','demo'], default='check')
    parser.add_argument('--simulate', action='store_true', help='仅用于 demo，显式启动一次 LIBERO 仿真')
    parser.add_argument('--layout', type=int, choices=range(1,31), default=1, metavar='1-30')
    parser.add_argument('--project', type=Path, default=Path.cwd(), help='原服务器项目目录')
    args = parser.parse_args()
    if (args.mode=='demo') != args.simulate:
        parser.error('单次仿真请使用 demo --simulate，离线模式请去掉 --simulate')
    with materialize() as root:
        agent, plan, skills = load(root)
        if args.mode=='demo':
            return simulate(root, agent, skills, args.layout, args.project)
        audit(root, agent, plan, replay=args.mode=='check')
    return 0


if __name__=='__main__':
    try:
        sys.exit(main())
    except (ValueError, RuntimeError, OSError, ImportError, zipfile.BadZipFile) as error:
        sys.exit('检查未完成 · ' + str(error))
