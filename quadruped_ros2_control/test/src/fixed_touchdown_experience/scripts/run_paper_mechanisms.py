#!/usr/bin/env python3
# 批量实验优先使用 run_suite.py：数据/图片按同名目录保存，完成后只保留绘图依赖。
# 文件功能：调用已安装的 paper_mechanism_sweep，运行论文机制扫描并复核、绘图。
# 输入输出：输入 --task、--data、--figure；输出原始 trials/curves、配置及程序哈希和三组图；可执行文件缺失时不构建。
"""Run the installed production-library experiment; deliberately never builds."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys


# 函数功能：查找已有可执行程序，运行指定机制扫描，归档源码和哈希，再调用独立复核及绘图脚本。
def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--task', type=Path, required=True)
    p.add_argument('--data', type=Path, required=True, help='New directory; parent must exist')
    p.add_argument('--figure', type=Path, required=True)
    p.add_argument('--replicates', type=int, default=100)
    p.add_argument('--mode', choices=['all', 'heatmap', 'delay', 'hermite'], default='all')
    p.add_argument('--executable', type=Path, help='Previously built paper_mechanism_sweep')
    args = p.parse_args()
    if not 1 <= args.replicates <= 10000:
        p.error('--replicates must be in [1,10000]')
    if not args.task.is_file() or args.data.exists() or not args.data.parent.is_dir():
        p.error('task must exist; data must be new and its parent must exist')
    executable = args.executable
    if executable is None:
        for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
            candidate = Path(prefix)/'lib/fixed_touchdown_experience/paper_mechanism_sweep'
            if candidate.is_file():
                executable = candidate
                break
    if executable is None or not executable.is_file():
        p.error('paper_mechanism_sweep is not built/installed. No build was attempted; supply --executable after building explicitly.')
    digest = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    command = [str(executable.resolve()), str(args.task.resolve()), str(args.data.resolve()),
               str(args.replicates), args.mode]
    subprocess.run(command, check=True)
    provenance = {'command': command, 'task_sha256': digest(args.task),
                  'executable_sha256': digest(executable), 'execution': 'offline production algorithm replay'}
    (args.data/'provenance.json').write_text(json.dumps(provenance, indent=2)+'\n')
    # Archive exactly the Python scripts used, next to the raw data.
    for name in ('run_paper_mechanisms.py', 'plot_paper_mechanisms.py', 'verify_paper_mechanisms.py',
                 'plot_figures.py'):
        shutil.copyfile(Path(__file__).with_name(name), args.data/name)
    subprocess.run([sys.executable, str(Path(__file__).with_name('verify_paper_mechanisms.py')),
                    str(args.data)], check=True)
    subprocess.run([sys.executable, str(Path(__file__).with_name('verify_paper_mechanisms.py')),
                    str(args.data), '--cost-only'], check=True)
    subprocess.run([sys.executable, str(Path(__file__).with_name('plot_paper_mechanisms.py')),
                    '--data', str(args.data), '--figure', str(args.figure)], check=True)


if __name__ == '__main__':
    main()
