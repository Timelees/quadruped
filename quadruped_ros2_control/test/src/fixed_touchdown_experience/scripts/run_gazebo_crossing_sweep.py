#!/usr/bin/env python3
# 批量实验优先使用 run_suite.py：数据/图片按同名目录保存，完成后只保留绘图依赖。
# 文件功能：批量运行独立障碍的受控显露实验，分别记录请求时刻、真实激活与整机通过事件。
# 输入输出：--data 保存 execution.csv；默认每格 10 次，可 --resume 续采；中间日志仅在临时目录。
"""Whole-robot Gazebo sweep. Success means observed passage, not IK/WBC certification."""
import argparse
import csv
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time
import numpy as np

FOOT_NAMES = {'FL_foot','FR_foot','RL_foot','RR_foot'}


# 函数功能：组合 Gazebo 机身与模型相对足位姿，检查四足球和机身越过障碍且在通道内的事件；不要求之后持续稳定。
def observed_passage(path, centre=-1.2, radius=.019):
    """Use simulator link poses; require all feet and the base beyond the bar in its lane."""
    if not path.exists():
        return None, None, 0
    frames = {}; approach=False; count=0
    with path.open() as stream:
        for row in csv.DictReader(stream):
            name=row['name']
            if name not in FOOT_NAMES | {'robot'}:continue
            t=float(row['sim_time']);p=tuple(float(row[a]) for a in 'xyz')
            frame=frames.setdefault(t,{})
            frame[name]=(p,tuple(float(row[k]) for k in ('qx','qy','qz','qw')))
            if name=='robot' and p[0]>centre+.35:approach=True
            if len(frame)==5:
                count+=1;base,q=frame['robot'];x,y,z,w=q
                rotation=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                                   [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                                   [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
                # Gazebo link poses are model-relative (same convention as
                # analyze_true_geometry.true_feet); compose with robot pose.
                feet=[rotation@np.array(frame[name][0])+np.array(base) for name in FOOT_NAMES]
                if (approach and base[0]<centre-.25 and base[2]>.10 and abs(base[1])<.5
                        and all(p[0]<centre-.015-radius and abs(p[1])<.5 for p in feet)):
                    return True,t,count
                # Retain one timestamp only; do not mix asynchronous link poses.
                frames.pop(t)
            if len(frames)>30:frames.pop(next(iter(frames)))
    return (False if count else None),None,count


# 函数功能：分析单轮真值通过、显露触发与同一摆动内激活时序，缺少仿真观测时保留缺测。
def analyze(stem, height, requested_remaining, trial, exit_code):
    result_path=stem.with_suffix('.json')
    result=json.loads(result_path.read_text()) if result_path.exists() else {}
    success,crossed_at,frames=observed_passage(stem.with_name(stem.name+'_gz_poses.csv'))
    reveal_path=stem.with_suffix('.reveal.json')
    events=json.loads(reveal_path.read_text()) if reveal_path.exists() else []
    trigger=next((e for e in events if e['event']=='trigger'),None)
    replans_path=stem.with_suffix('.replans.json')
    replans=json.loads(replans_path.read_text()) if replans_path.exists() else {}
    decision=None
    if trigger:
        decision=next((r for r in replans.get('decisions',[]) if r['leg']==trigger['leg']
                       and r['activation']>=trigger['controller_time']-1e-6 and r.get('remaining') is not None
                       and abs(r['activation']+r['remaining']-trigger['liftoff']-trigger['swing_duration_s'])<.015),None)
    remaining=decision['remaining'] if decision else None
    # Fixed nearest 50 ms centres, half-open [centre-25, centre+25) bins.
    bin_time=round(math.floor((remaining+.025)/.05)*.05,9) if remaining is not None else None
    if bin_time is not None and not .05<=bin_time<=.35:bin_time=None
    return dict(height_m=height,requested_remaining_s=requested_remaining,trial=trial,
                remaining_s=remaining,remaining_bin_s=bin_time,execution_observed=success is not None,
                reveal_remaining_s=trigger['swing_duration_s']*(1-trigger['observed_phase']) if trigger else None,
                execution_success=int(success) if success is not None else '',
                crossed_ros_s=crossed_at,pose_frames=frames,triggered=trigger is not None,
                trigger_controller_s=trigger['controller_time'] if trigger else None,
                trigger_leg=trigger['leg'] if trigger else None,
                decision_outcome=decision['outcome'] if decision else None,
                applied_updates=result.get('replan_applied',0),simulator_result=result.get('result','infrastructure_failure'),
                driver_exit_code=exit_code,prefix=str(stem.resolve()))


# 函数功能：将已完成的逐轮结果写入 CSV，保留完整运行列表。
def save(path,rows):
    temporary=path.with_name(path.name+'.tmp')
    with temporary.open('w',newline='') as f:
        fields=list(dict.fromkeys(key for row in rows for key in row))
        writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerows(rows)
    temporary.replace(path)


# 函数功能：按高度汇总有效观测、通过事件和基础设施失败，兼容 CSV 续采的字符串字段。
def summarize(folder,rows):
    observed=[r for r in rows if r['execution_observed'] in (True,'True')]
    by_height=[]
    for height in sorted({float(r['height_m']) for r in rows}):
        selected=[r for r in observed if float(r['height_m'])==height]
        successes=sum(int(r['execution_success']) for r in selected)
        by_height.append(dict(height_m=height,attempts=len(selected),successes=successes,
                              success_rate=successes/len(selected) if selected else None))
    report=dict(trials=len(rows),observed_trials=len(observed),
                successes=sum(int(r['execution_success']) for r in observed),
                infrastructure_failures=len(rows)-len(observed),heights=by_height,
                applied_updates=sum(int(r['applied_updates']) for r in rows),
                timing_matched_trials=sum(r['remaining_s'] not in (None,'','None') for r in rows),
                claim='Whole-robot obstacle passage only. Success does not establish that an online update caused passage.',
                limitation='Pass rates use distinct observed trials; plotting displays only cells that meet the configured sample target.')
    save(folder/'success_by_height.csv',by_height)
    return report


# 函数功能：按高度、请求剩余时间和种子串行运行显露条件，或仅重算既有数据，并保存逐轮与分组结果。
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data',type=Path,required=True)
    p.add_argument('--replicates',type=int,default=10)
    p.add_argument('--resume',action='store_true',help='跳过 execution.csv 中已完成的相同条件和种子')
    p.add_argument('--max-new-trials',type=int,help='本次最多新增轮数；省略则采完全部条件')
    p.add_argument('--domain',type=int,default=193)
    p.add_argument('--speed',type=float,default=.25,help='Physical forward target speed [m/s]')
    p.add_argument('--heights',nargs='+',type=float,default=[.02,.04,.06,.08,.10,.12])
    p.add_argument('--remaining',nargs='+',type=float,default=[.05,.10,.15,.20,.25,.30,.35])
    p.add_argument('--analyze-existing',action='store_true',help='Recompute passage outcomes from saved true Gazebo poses; do not simulate')
    args=p.parse_args()
    if args.replicates<1 or not math.isfinite(args.speed) or args.speed<=0 or any(not .02<=h<=.16 for h in args.heights) or any(not .01<t<.4 for t in args.remaining):
        p.error('invalid sweep range')
    if args.analyze_existing:
        rows=[]
        for path in sorted(args.data.glob('h*.json')):
            match=re.fullmatch(r'h(\d+)_t(\d+)_r(\d+)',path.stem)
            if match:
                h,t,r=map(int,match.groups())
                result=json.loads(path.read_text())
                rows.append(analyze(path.with_suffix(''),h/100,t/1000,r,0 if result['result']=='passed' else 1))
        if not rows:raise ValueError('no completed trials')
        save(args.data/'execution.csv',rows)
        print(json.dumps(summarize(args.data,rows)))
        return
    args.data.mkdir(parents=True,exist_ok=args.resume)
    table=args.data/'execution.csv'
    rows=[]
    if table.exists():
        if not args.resume:
            p.error('数据已存在，请使用 --resume')
        with table.open() as stream:
            rows=list(csv.DictReader(stream))
    # 每格复用同一组配对种子；禁止同一条件重复进入分母。
    completed={}
    for row in rows:
        if float(row.get('physical_speed_mps') or .25)!=args.speed:
            raise ValueError('续采目标速度与已有数据不同')
        key=(round(float(row['height_m']),8),round(float(row['requested_remaining_s']),8),int(row['trial']))
        if key in completed:
            raise ValueError(f'重复条件：{key}')
        completed[key]=row
    workspace=next(q for q in Path(__file__).resolve().parents if (q/'src/quadruped_ros2_control/controllers').is_dir())
    library=workspace/'install/ocs2_quadruped_controller/lib/ocs2_quadruped_controller/libocs2_quadruped_controller.so'
    digest=hashlib.sha256(library.read_bytes()).hexdigest()
    task=workspace/'src/quadruped_ros2_control/descriptions/cyberdog_description/config/ocs2/task.info'
    task_digest=hashlib.sha256(task.read_bytes()).hexdigest()
    for row in rows:
        if row.get('controller_sha256') and row['controller_sha256']!=digest:
            raise ValueError('续采控制器版本与已有数据不同')
        if row.get('task_sha256') and row['task_sha256']!=task_digest:
            raise ValueError('续采任务配置与已有数据不同')
    lock_path=Path(tempfile.gettempdir())/('fixed_touchdown_grid_'+hashlib.sha256(str(args.data.resolve()).encode()).hexdigest()[:12]+'.lock')
    with lock_path.open('w') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        added=0
        for trial in range(args.replicates):
            for height in args.heights:
                for remaining in args.remaining:
                    key=(round(height,8),round(remaining,8),trial)
                    if key in completed:
                        continue
                    if args.max_new_trials is not None and added>=args.max_new_trials:
                        print(f'本次新增 {added} 轮，完整目标 {len(args.heights)*len(args.remaining)*args.replicates} 轮；可 --resume 续采。',flush=True)
                        return
                    if hashlib.sha256(library.read_bytes()).hexdigest()!=digest or hashlib.sha256(task.read_bytes()).hexdigest()!=task_digest:
                        raise RuntimeError('采集期间控制器或配置已变更，停止以保持批次一致')
                    name=f'h{height*100:02.0f}_t{remaining*1000:03.0f}_r{trial}'
                    # 运行配置、日志及大体积位姿仅用于本轮判定；最终 CSV 是逐轮绘图输入。
                    for attempt in range(3):
                        with tempfile.TemporaryDirectory(prefix='fixed_touchdown_grid_') as folder:
                            stem=Path(folder)/name
                            command=[sys.executable,str(Path(__file__).with_name('run_experiment.py')),
                                     '--output',str(stem),'--height',str(height),'--speed',str(args.speed),'--seconds','65','--domain',str(args.domain),
                                     '--seed',str(20261124+trial),'--reveal','--truth-map',
                                     '--reveal-phase',str(1-remaining/.4),'--reveal-x','-.70']
                            started=time.monotonic()
                            with (Path(folder)/'driver.log').open('w') as log:
                                code=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,env=dict(os.environ)).returncode
                            row=analyze(stem,height,remaining,trial,code)
                            row.update(prefix=name,seed=20261124+trial,physical_speed_mps=args.speed,controller_sha256=digest,
                                       task_sha256=task_digest,wall_seconds=time.monotonic()-started)
                            if row['execution_observed'] and row['simulator_result'] not in ('driver_error','probe_error','infrastructure_failure'):
                                break
                            failures=args.data/'infrastructure_attempts.csv'
                            prior=[]
                            if failures.exists():
                                with failures.open() as stream:
                                    prior=list(csv.DictReader(stream))
                            row['attempt']=attempt+1
                            launch_log=stem.with_suffix('.launch.log')
                            row['diagnostic']=(Path(folder)/'driver.log').read_text(errors='replace')[-1000:]
                            if launch_log.exists():
                                row['diagnostic']+='\n'+launch_log.read_text(errors='replace')[-2000:]
                            save(failures,prior+[row])
                    else:
                        raise RuntimeError(f'{name} 连续三次无有效仿真观测；停止，未计为机器人失败，可 --resume 重试。')
                    rows.append(row);completed[key]=row;save(table,rows);added+=1
                    print(f"{len(rows)}/{len(args.heights)*len(args.remaining)*args.replicates} {name}: passage={row['execution_success']} result={row['simulator_result']} wall={row['wall_seconds']:.1f}s",flush=True)
        print(f'完整采集完成：{len(rows)} 轮。',flush=True)
        summarize(args.data,rows)



if __name__=='__main__':main()
