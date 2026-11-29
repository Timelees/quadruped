#!/usr/bin/env python3
# 文件功能：统一采集、整理及重绘固定触地实验，数据和图片按同一实验名配对保存。
# 输入输出：--name NAME 对应 data/NAME 和 figure/NAME；--import-data 整理已有数据，--replot-only 只重绘。
"""统一实验入口；不执行构建，最终图片仅 PNG/SVG，临时日志不进入结果目录。"""
import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

WORKSPACE = next(p for p in Path(__file__).resolve().parents
                 if (p/'src/quadruped_ros2_control/controllers').is_dir())
PACKAGE = WORKSPACE/'src/quadruped_ros2_control/test/src/fixed_touchdown_experience'
SCRIPTS = PACKAGE/'scripts'

# 这些文件是当前绘图代码实际读取的输入；JSON 保存曲线、几何或投影，不是运行报告。
PLOT_INPUTS = (
    'mechanism/mechanism_scan.csv', 'mechanism/mechanism_events.jsonl',
    'paper_mechanisms/trials.csv', 'paper_mechanisms/manifest.json',
    'gazebo_grid/execution.csv',
    'extended/sweep/trials.csv', 'extended/sweep/full_clearance.csv',
    'extended/reference_hulls.jsonl', 'extended/gazebo_pilot.replans.json',
    'extended/selected_control.csv', 'extended/input_bounds.csv',
    'extended/input_slice.json', 'extended/selected_swing.json',
    'extended/selected_hocbf.csv', 'extended/selected_hocbf_swing.json',
)


# 函数功能：执行已有程序，统一数值库线程数及无缓存环境；非零退出立即终止当前流程。
def run(command, extra_env=None):
    env=dict(os.environ, PYTHONNOUSERSITE='1', PYTHONDONTWRITEBYTECODE='1',
             OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1',
             MPLCONFIGDIR='/tmp/fixed_touchdown_suite_mpl')
    env.update(extra_env or {})
    subprocess.run(list(map(str,command)),check=True,env=env)


# 函数功能：枚举绘图必需文件和有效触地/执行运行；排除日志、辅助 JSON、异常归档和源码副本。
def plot_inputs(source):
    paths=[source/name for name in PLOT_INPUTS]
    for mode in ('off','hocbf','full'):
        stem=source/'execution'/('natural10_'+mode)
        paths.extend(stem.with_name(stem.name+suffix) for suffix in
                     ('.json','.manifest.json','.csv','_wbc.csv','_gz_poses.csv','.world.sdf'))
    for height in (10,12,14):
        trials=sorted((source/'timing').glob(f'h{height}_repeat_[0-9][0-9][0-9].json'))
        if not trials:
            raise FileNotFoundError(f'缺少 {height} cm 触地运行数据')
        for trial in trials:
            paths.extend((trial,trial.with_suffix('.manifest.json'),trial.with_suffix('.csv'),
                          trial.with_name(trial.stem+'_wbc.csv')))
    # 已完成的 MuJoCo 校准作为独立证据归档，保留其可绘图原始 CSV，不混入 Gazebo 分母。
    for group in ('mujoco_calibration','mujoco_flat_control'):
        if (source/group/'execution.csv').exists():
            paths.extend((source/group).rglob('*.csv'))
    for path in paths:
        if not path.is_file():
            raise FileNotFoundError(f'缺少绘图输入：{path}')
    return paths


# 函数功能：将绘图依赖复制到暂存目录；保留数据相对路径，不修改来源，也不复制无关运行产物。
def copy_inputs(source, destination):
    for path in plot_inputs(source):
        target=destination/path.relative_to(source)
        target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(path,target)


# 函数功能：用配套数据重绘全部 21 张图，派生表写入 data 分支；删除不再作为输入使用的 JSON 统计报告。
def plot_results(data, figures):
    timing=sorted((data/'timing').glob('h*_repeat_[0-9][0-9][0-9].json'))
    execution=[data/'execution'/f'natural10_{mode}.json' for mode in ('off','hocbf','full')]
    run([sys.executable,SCRIPTS/'plot_figures.py','--mechanism',data/'mechanism',
         '--extended',data/'extended','--timing-trials',*timing,
         '--execution-trials',*execution,'--output',figures,
         '--source-output',data/'analysis'])
    run([sys.executable,SCRIPTS/'plot_paper_mechanisms.py','--data',data/'paper_mechanisms',
         '--execution',data/'gazebo_grid/execution.csv','--figure',figures,
         '--source-output',data/'analysis/paper_mechanisms'])
    # 派生 JSON 只供旧协议报告使用；重绘所需 JSON 均在 PLOT_INPUTS 或逐轮记录中。
    for path in (data/'analysis').rglob('*.json'):
        path.unlink()
    for name in ('best_time_segment.json','runtime_quantiles.json','hull_display_transform.json','selected_hull.json'):
        (data/'extended'/name).unlink(missing_ok=True)
    # 原始逐轮文件不删行，失败运行和图外触地观测仍保留在分母与源表中。
    calibrated_data=(data/'mujoco_calibration/execution.csv').exists()
    if calibrated_data:
        run([sys.executable,SCRIPTS/'plot_mujoco_calibration.py','--data',data,
             '--figure',figures/'calibration'])
    expected=23 if calibrated_data else 21
    pngs=list(figures.rglob('*.png'));svgs=list(figures.rglob('*.svg'))
    if len(pngs)!=expected or len(svgs)!=expected or {p.relative_to(figures).with_suffix('') for p in pngs}!={p.relative_to(figures).with_suffix('') for p in svgs}:
        raise RuntimeError(f'图件不完整：PNG={len(pngs)}, SVG={len(svgs)}')
    if any(p.suffix not in ('.png','.svg') for p in figures.rglob('*') if p.is_file()):
        raise RuntimeError('图片目录出现 PNG/SVG 以外的文件')


# 函数功能：在临时目录串行采集完整协议，调用已有实验入口和安装后的 C++ 程序，不执行构建。
def collect(data, domain):
    workspace=next(p for p in PACKAGE.parents if (p/'src/quadruped_ros2_control/controllers').is_dir())
    config=workspace/'src/quadruped_ros2_control/descriptions/cyberdog_description/config/ocs2/task.info'
    binaries=workspace/'install/fixed_touchdown_experience/lib/fixed_touchdown_experience'
    # 先核对全部离线程序存在，避免先启动仿真后才发现依赖缺失。
    for name in ('mechanism_experiment','feasibility_sweep','hull_export','paper_mechanism_sweep'):
        if not (binaries/name).is_file():
            raise FileNotFoundError(f'缺少已安装实验程序（本脚本不构建）：{binaries/name}')
    data.mkdir()
    run([binaries/'mechanism_experiment',data/'mechanism',config])
    run([binaries/'feasibility_sweep',config,data/'extended/sweep','.4'])
    run([binaries/'hull_export',data/'extended/sweep/accepted.jsonl',data/'extended/sweep/hulls_instantiated.jsonl'])
    run([binaries/'hull_export','--reference',data/'extended/reference_hulls.jsonl'])
    run([sys.executable,SCRIPTS/'audit_sweep_clearance.py',data/'extended/sweep'])
    run([binaries/'paper_mechanism_sweep',config,data/'paper_mechanisms','100','all'])
    # 三种模式自然感知消融；跌倒/超时属于实验结果，只有缺少完整结果才作为采集失败。
    for mode in ('off','hocbf','full'):
        run_trial(data/'execution'/f'natural10_{mode}',domain,mode)
    pilot=data/'extended/gazebo_pilot'
    run_trial(pilot,domain,'full',{'FIXED_TOUCHDOWN_EXPORT':str(data/'extended/wbc.jsonl')})
    run([sys.executable,SCRIPTS/'analyze_extended.py',data/'extended'])
    run([sys.executable,SCRIPTS/'run_gazebo_crossing_sweep.py','--data',data/'gazebo_grid','--replicates','10','--domain',domain])
    run([sys.executable,SCRIPTS/'collect_timing.py','--data',data/'timing','--target','100','--max-runs','80','--domain',domain])


# 函数功能：运行单个无界面独立 10 cm 障碍实验，允许有完整结果的跌倒/超时，基础设施失败则终止。
def run_trial(stem, domain, mode, extra_env=None):
    import json
    command=[sys.executable,SCRIPTS/'run_experiment.py','--output',stem,'--height','.10',
             '--speed','.25','--seconds','65','--domain',domain,'--seed','194','--safety',mode]
    try:
        run(command,extra_env)
    except subprocess.CalledProcessError:
        path=stem.with_suffix('.json')
        if not path.exists() or json.loads(path.read_text()).get('result') not in ('fell','timeout','controller_passive'):
            raise


# 函数功能：选择新采集、导入或重绘模式；所有步骤成功后替换成对目录，失败时原始结果不受影响。
def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--name',required=True,help='对应 data/NAME 与 figure/NAME')
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--import-data',type=Path,help='整理已有完整数据，不运行仿真')
    mode.add_argument('--replot-only',action='store_true',help='从 data/NAME 重绘，不运行仿真')
    parser.add_argument('--domain',type=int,default=218)
    args=parser.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]*',args.name):
        parser.error('name 只允许字母、数字、下划线和连字符')
    final_data=PACKAGE/'data'/args.name;final_figures=PACKAGE/'figure'/args.name
    if not (args.import_data or args.replot_only) and (final_data.exists() or final_figures.exists()):
        parser.error('新实验名已存在；使用 --replot-only 或指定新名称')
    if args.replot_only:
        # 重绘只读取原始表，不替换 data 目录；允许采集器原子更新 execution.csv。
        with tempfile.TemporaryDirectory(prefix='.replot-',dir=PACKAGE) as temporary:
            staged=Path(temporary)/'figure'
            plot_results(final_data,staged)
            previous=Path(temporary)/'previous'
            if final_figures.exists():
                final_figures.rename(previous)
            try:
                staged.rename(final_figures)
            except BaseException:
                if previous.exists():
                    previous.rename(final_figures)
                raise
        print(f'图片：{final_figures}；21 张 PNG/SVG。原始数据未替换。')
        return
    # 同一文件系统暂存，成功后通过重命名发布；重绘失败不清理现有数据。
    with tempfile.TemporaryDirectory(prefix='.suite-',dir=PACKAGE) as temporary:
        scratch=Path(temporary);source=args.import_data.resolve() if args.import_data else final_data
        collecting=not (args.import_data or args.replot_only)
        if collecting:
            source=PACKAGE/'data'/(args.name+'_incomplete')
            if source.exists():
                parser.error(f'未完成采集目录已存在，请先检查或改用新名称：{source}')
            source.parent.mkdir(exist_ok=True)
            # 原始采集在 data 下持久保存；采集、分析或绘图任一步失败均可找回。
            print(f'采集中间记录：{source}；完成后自动精简。',flush=True)
            collect(source,args.domain)
        data=scratch/'data';figures=scratch/'figure'
        copy_inputs(source,data)
        plot_results(data,figures)
        # 将派生表和图注中的暂存路径改回最终目录，避免留下不可用的来源链接。
        for path in data.rglob('*'):
            if path.is_file() and path.suffix in ('.csv','.txt'):
                text=path.read_text()
                if str(data) in text:
                    path.write_text(text.replace(str(data),str(final_data)))
        final_data.parent.mkdir(exist_ok=True);final_figures.parent.mkdir(exist_ok=True)
        # 先保存旧目录到暂存区，双目录发布异常时回滚；成功后才随暂存区清理。
        published=[];backups=[]
        try:
            for target,replacement in ((final_data,data),(final_figures,figures)):
                if target.exists():
                    previous=scratch/('old-'+target.parent.name)
                    target.rename(previous);backups.append((target,previous))
                replacement.rename(target);published.append(target)
        except BaseException:
            for target in reversed(published):
                shutil.rmtree(target)
            for target,previous in reversed(backups):
                previous.rename(target)
            raise
        if collecting:
            shutil.rmtree(source)
    print(f'数据：{final_data}\n图片：{final_figures}\n21 张图，仅 PNG/SVG；无持久化日志或 PDF。')


if __name__=='__main__':
    main()
