#!/usr/bin/env python3
# 文件功能：按相同种子运行完整 MPC/WBC + MuJoCo 接触动力学；优先执行与既有 Gazebo 的配对校准。
# 输入输出：逐轮 execution.csv、校准 comparison.csv；临时模型和运行日志在 /tmp，不构建任何包。
import argparse
import csv
import hashlib
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import yaml

from prepare_mujoco import build
import xml.etree.ElementTree as ET


# 函数功能：原子保存逐轮实验表，后续绘图只读取已完整写入的记录。
def save(path, rows):
    if not rows:return
    temporary=path.with_suffix('.tmp')
    with temporary.open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    temporary.replace(path)


# 函数功能：将两引擎同条件同种子的事件并排列出，不把校准一致性伪装成真实成功率。
def compare(gazebo, mujoco):
    lookup={(round(float(x['height_m']),8),round(float(x['requested_remaining_s']),8),int(x['trial'])):x for x in gazebo}
    rows=[]
    for row in mujoco:
        key=(round(float(row['height_m']),8),round(float(row['requested_remaining_s']),8),int(row['trial']))
        if key not in lookup:continue
        original=lookup[key]
        if original['execution_observed']!='True' or row['execution_observed']!='True':continue
        recorded=original.get('seed','')
        if recorded and int(recorded)!=int(row['seed']):
            raise ValueError('Recorded Gazebo and MuJoCo seeds differ for a matched trial ID')
        g=int(original['execution_success']);m=int(row['execution_success'])
        rows.append(dict(height_m=key[0],remaining_s=key[1],trial=key[2],seed=row['seed'],gazebo_pass=g,mujoco_pass=m,
                         agreement=int(g==m),gazebo_seed_recorded=recorded,seed_pair_verified=int(bool(recorded)),mujoco_real_time_factor=row['real_time_factor']))
    return rows


# 函数功能：准备隔离 YAML、模型和版本标记，串行运行并保留所有物理失败；基础设施失败立即停止。
def main():
    p=argparse.ArgumentParser(description=__doc__)
    ws=next(x for x in Path(__file__).resolve().parents if (x/'src/quadruped_ros2_control/controllers').is_dir())
    exp=Path(__file__).resolve().parents[1]
    p.add_argument('--data',type=Path,required=True)
    p.add_argument('--gazebo',type=Path,default=exp/'data/current_20261127/gazebo_grid/execution.csv')
    p.add_argument('--flat-control',action='store_true',help='独立平地闭环对照，不纳入障碍配对校准')
    p.add_argument('--calibration',action='store_true',help='只跑已有 Gazebo 的同条件种子')
    p.add_argument('--standalone',action='store_true',help='独立 MuJoCo 采集，不读取或比较 Gazebo 数据')
    p.add_argument('--speed',type=float,default=.25,help='目标物理速度，m/s')
    p.add_argument('--replicates',type=int,default=10)
    p.add_argument('--max-new-trials',type=int)
    p.add_argument('--heights',nargs='+',type=float,help='只运行指定障碍高度，用于分级闭环检查')
    p.add_argument('--remaining',nargs='+',type=float,help='只运行指定请求剩余时间')
    p.add_argument('--resume',action='store_true')
    p.add_argument('--diagnostics-dir',type=Path,help='调试时保存模型、日志和状态到指定临时目录；不放入正式 data')
    a=p.parse_args()
    if a.standalone and a.calibration:p.error('--standalone and --calibration are mutually exclusive')
    if not math.isfinite(a.speed) or a.speed<=0:p.error('--speed must be finite and positive')
    if a.replicates<1 or (a.max_new_trials is not None and a.max_new_trials<1):p.error('sample counts must be positive')
    # 沿用现有源文件/安装库一致性检查；缺少新接口时不偷偷使用旧异步控制器。
    sys.path.insert(0,str(exp.parent/'terrainSafetyCorridor_test'))
    from run_acceptance import require_fresh_library
    manifest=require_fresh_library(ws)
    binary=ws/'install/fixed_touchdown_experience/lib/fixed_touchdown_experience/mujoco_execution'
    if not binary.is_file():raise RuntimeError('MuJoCo 实验尚未构建；请先明确授权构建控制器及实验包')
    description=ws/'src/quadruped_ros2_control/descriptions/cyberdog_description'
    reference=(description/'config/ocs2/reference.info').read_text()
    speed=float(re.search(r'(?m)^targetDisplacementVelocity\s+([0-9.]+)',reference)[1])
    config=yaml.safe_load((description/'config/gazebo.yaml').read_text())
    parameters=config['ocs2_quadruped_controller']['ros__parameters']
    if a.speed>speed:p.error('--speed exceeds configured forward velocity limit')
    parameters.update(synchronous_simulation_mpc=True,use_sim_time=True,experiment_forward_input=a.speed/speed)
    original=[]
    if not a.standalone:
        with a.gazebo.open() as stream:original=list(csv.DictReader(stream))
    conditions=[(float(r['height_m']),float(r['requested_remaining_s']),int(r['trial'])) for r in original] if a.calibration else [(h,t,r) for r in range(a.replicates) for h in (.02,.04,.06,.08,.10,.12) for t in (.05,.10,.15,.20,.25,.30,.35)]
    if a.flat_control:conditions=[(0.,.35,r) for r in range(a.replicates)]
    conditions=[(h,t,r) for h,t,r in conditions if
                (not a.heights or any(abs(h-x)<1e-8 for x in a.heights)) and
                (not a.remaining or any(abs(t-x)<1e-8 for x in a.remaining))]
    if not conditions:p.error('no matching conditions')
    if len(set(conditions))!=len(conditions):raise ValueError('Duplicate condition/trial IDs')
    a.data.mkdir(parents=True,exist_ok=a.resume)
    table=a.data/'execution.csv';rows=[]
    if table.exists():
        with table.open() as stream:rows=list(csv.DictReader(stream))
    digest=manifest['sha256'];task_digest=hashlib.sha256((description/'config/ocs2/task.info').read_bytes()).hexdigest()
    runner_digest=hashlib.sha256(Path(__file__).read_bytes()+binary.read_bytes()+Path(__file__).with_name('prepare_mujoco.py').read_bytes()).hexdigest()
    # 协议输入也参与续采校验；模型或参数变化不能混入同一统计分母。
    input_digest=hashlib.sha256((description/'urdf/robot.urdf').read_bytes()+
        (description/'config/gazebo.yaml').read_bytes()+reference.encode()).hexdigest()
    for r in rows:
        if r['controller_sha256']!=digest or r['task_sha256']!=task_digest or r['runner_sha256']!=runner_digest or r['input_sha256']!=input_digest:raise ValueError('Resume version mismatch')
        if abs(float(r.get('physical_speed_mps',.25))-a.speed)>1e-9:raise ValueError('Resume speed mismatch')
    done={(float(r['height_m']),float(r['requested_remaining_s']),int(r['trial'])) for r in rows}
    added=0
    for h,t,r in conditions:
        if (h,t,r) in done:continue
        if a.max_new_trials is not None and added>=a.max_new_trials:break
        with tempfile.TemporaryDirectory(prefix='fixed_touchdown_mujoco_') as temp:
            folder=Path(temp);model=folder/'robot.xml';settings=folder/'controller.yaml';output=folder/'execution.csv'
            ET.ElementTree(build(description/'urdf/robot.urdf',h)).write(model,encoding='unicode')
            settings.write_text(yaml.safe_dump(config))
            command=[str(binary),str(model),str(output),str(h),str(t),str(20261124+r),'65','--ros-args','--params-file',str(settings)]
            with (folder/'run.log').open('w') as log:
                result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=300,env=dict(os.environ,OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1'))
            if a.diagnostics_dir:
                diagnostic=a.diagnostics_dir/f'h{h*100:.0f}_t{t*1000:.0f}_r{r}'
                shutil.copytree(folder,diagnostic,dirs_exist_ok=True)
            if result.returncode or not output.exists():raise RuntimeError((folder/'run.log').read_text(errors='replace')[-5000:])
            with output.open() as stream:row=next(csv.DictReader(stream))
            # 只归档可绘图的原始状态表，日志、模型和 WBC 调试表留在临时目录。
            state_dir=a.data/'states';state_dir.mkdir(exist_ok=True)
            state_name=f'states/h{h*100:.0f}_t{t*1000:.0f}_r{r}.csv'
            shutil.copy2(str(output)+'.states.csv',a.data/state_name)
            row.update(trial=r,state_file=state_name,physical_speed_mps=a.speed,controller_sha256=digest,task_sha256=task_digest,
                       runner_sha256=runner_digest,input_sha256=input_digest,
                       protocol='mujoco_synchronous_truth_map_direct_heading_v3')
            rows.append(row);save(table,rows);added+=1
            print(f'{len(rows)}/{len(conditions)} h={h:.2f} remaining={t:.2f} seed={20261124+r}: {row["simulator_result"]}; RTF={row["real_time_factor"]}',flush=True)
    paired=compare(original,rows) if not a.standalone else [];save(a.data/'comparison.csv',paired)
    if paired:print(f'配对事件一致 {sum(int(x["agreement"]) for x in paired)}/{len(paired)}；必须结合高度分组通过率及两种协议差异判断可比性。')
    if a.standalone:print('独立 MuJoCo 结果；未读取或比较 Gazebo 数据。')
    else:print('本程序不自动替换图 c；完成闭环与跨引擎校准后，才使用 MuJoCo 独立结果绘图。')


if __name__=='__main__':main()
