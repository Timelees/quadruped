#!/usr/bin/env python3
# 批量实验优先使用 run_suite.py：数据/图片按同名目录保存，完成后只保留绘图依赖。
# 文件功能：串行采集不同独立障碍高度的触地力上升沿，保留失败运行和采集顺序。
# 输入输出：通过 --data 指定目录；按每高度目标数量续采，输出 h*_repeat_* 原始记录和 collection_progress.json。
"""Collect actual crossing-foot force onsets, preserving failures and run order.

Start only after the controller build has finished and the workspace is sourced.
Runs are serialized; existing data are read, never overwritten. Quotas count
obstacle-overlapping 0.4 s forward swings, not flat-ground footsteps.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

from plot_figures import collect_touchdown


# 函数功能：按 10/12/14 cm 高度顺序复用已有记录并串行续采，直到触地配额达到目标或运行预算用尽。
def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data',type=Path,required=True)
    parser.add_argument('--target',type=int,default=100)
    parser.add_argument('--max-runs',type=int,default=80,help='Per-height ceiling, including existing runs')
    parser.add_argument('--domain',type=int,default=196)
    args=parser.parse_args()
    if args.target<100 or args.max_runs<1:parser.error('Need at least 100 events and a positive run budget')
    workspace=next(p for p in Path(__file__).resolve().parents if (p/'src/quadruped_ros2_control/controllers').is_dir())
    sys.path.insert(0,str(workspace/'src/quadruped_ros2_control/test/src/terrainSafetyCorridor_test'))
    import analyze_online_trial as helper
    args.data.mkdir(parents=True,exist_ok=True)
    status={}
    for height in (10,12,14):
        for index in range(args.max_runs+1):
            trials=sorted(args.data.glob(f'h{height}_repeat_*.json'))
            trials=[p for p in trials if p.stem[-3:].isdigit()]
            events,selection=collect_touchdown(trials,helper)
            crossing=[e for e in events.get(height,[]) if e['obstacle_overlap']]
            status[str(height)]=dict(events=len(crossing),runs=len(trials),quota=args.target)
            (args.data/'collection_progress.json').write_text(json.dumps(status,indent=2)+'\n')
            print(json.dumps(status),flush=True)
            if len(crossing)>=args.target:break
            if index==args.max_runs:raise RuntimeError(f'{height} cm quota incomplete; all raw attempts retained')
            stem=args.data/f'h{height}_repeat_{index:03d}'
            if stem.with_suffix('.json').exists():continue
            # Paired seeds across height; retain the validated stand/turn route.
            # Starting the simulator with a rotated base is not equivalent to
            # turning after initialization of the controller's world reference.
            cmd=[sys.executable,str(Path(__file__).with_name('run_experiment.py')),
                 '--output',str(stem),'--domain',str(args.domain),'--seed',str(20261122+index),
                 '--height',str(height/100),'--speed','.25','--seconds','600','--passes','16']
            with stem.with_suffix('.driver.log').open('w') as log:
                result=subprocess.run(cmd,cwd=workspace,stdout=log,stderr=subprocess.STDOUT,env=dict(os.environ))
            if not stem.with_suffix('.json').exists():
                raise RuntimeError(f'No result from {stem}, exit {result.returncode}; inspect driver log')
            # Falls are experimental outcomes, not collection infrastructure errors.
    return 0


if __name__=='__main__':sys.exit(main())
