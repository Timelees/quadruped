#!/usr/bin/env python3
# 文件功能：绘制剩余时间、规划延迟和 Hermite 修正时长三组机制图，并导出分组统计。
# 输入输出：输入 --data 中 trials.csv、manifest.json，可选 --execution 接入 Gazebo passage 表；输出 --figure。
"""Three section-4.5 figures, with source aggregates and offline scope preserved."""
import argparse
from collections import defaultdict
import csv
import json
import math
import os
from pathlib import Path
import sys


# 函数功能：读取记录中的数值字段并转换为浮点数。
def number(row, key):
    return float(row[key])


# 函数功能：计算指定指标的尝试比例，空分母或非法数值不按零成功处理。
def rate(rows, key):
    """All attempted rows stay in the denominator. Missing observations are not zero."""
    values = [number(r, key) for r in rows]
    if not values or not all(math.isfinite(v) and v in (0, 1) for v in values):
        raise ValueError(f'incomplete binary outcome: {key}')
    return sum(values)/len(values)


# 函数功能：根据成功数和总数计算描述性的 Wilson 95% 比例区间。
def wilson(successes, n):
    z = 1.959963984540054
    denominator = 1+z*z/n
    centre = (successes/n+z*z/(2*n))/denominator
    half = z*math.sqrt(successes/n*(1-successes/n)/n+z*z/(4*n*n))/denominator
    return max(0, centre-half), min(1, centre+half)


# 函数功能：按给定条件字段分组，对所有尝试统计指标比例、样本数及 Wilson 区间。
def aggregate(rows, keys, metrics):
    groups = defaultdict(list)
    for row in rows:
        groups[tuple(row[k] for k in keys)].append(row)
    result = []
    for key, group in sorted(groups.items()):
        out = dict(zip(keys, key)); out['n'] = len(group)
        for metric in metrics:
            value = rate(group, metric)
            low, high = wilson(round(value*len(group)), len(group))
            out.update({metric: value, metric+'_low': low, metric+'_high': high})
        result.append(out)
    return result


# 函数功能：核对声明的条件网格、配对种子、唯一身份及准入门槛，拒绝缺行、重复或绕过门槛的数据。
def validate(rows, manifest):
    if len(rows) != manifest['rows'] or len({r['id'] for r in rows}) != len(rows):
        raise ValueError('row count mismatch or duplicate trial id')
    repeats = manifest['replicates']
    expected_per_seed = {'heatmap': 42, 'delay': 126, 'hermite': 63}
    modes = list(expected_per_seed) if manifest['mode'] == 'all' else [manifest['mode']]
    if len(rows) != repeats*sum(expected_per_seed[m] for m in modes):
        raise ValueError('incomplete experiment grid')
    for experiment in modes:
        selected = [r for r in rows if r['experiment'] == experiment]
        by_trial = defaultdict(list)
        signatures = set()
        for r in selected:
            by_trial[r['trial']].append(r)
            signature = tuple(r[k] for k in ('trial','height_m','remaining_s','request_s','delay_s','method','eta'))
            if signature in signatures:
                raise ValueError('duplicate paired condition')
            signatures.add(signature)
        if len(by_trial) != repeats or any(len(g) != expected_per_seed[experiment] for g in by_trial.values()):
            raise ValueError('incomplete paired seeds')
        # 函数功能：提取当前实验族的配对条件键，用于检查同一种子下条件是否重复。
        def condition(r):
            return tuple(round(number(r,k),9) for k in ('height_m','remaining_s','request_s','delay_s','eta'))+(r['method'],)
        if experiment == 'heatmap':
            expected = {(round(.02*h,9),round(.05*b,9),round(.4-.05*b,9),0.,0.,'activation_clock')
                        for h in range(1,7) for b in range(1,8)}
        elif experiment == 'delay':
            expected = {(h,round(.4-t-d,9),t,d,0.,m) for h in (.04,.08,.12) for t in (.08,.16,.24)
                        for d in (0.,.02,.04,.06,.08,.10,.14) for m in ('request_clock','activation_clock')}
        else:
            expected = {(h,t,round(.4-t,9),0.,eta,'activation_clock') for h in (.04,.08,.12)
                        for t in (.16,.24,.32) for eta in (.05,.10,.20,.35,.50,.75,1.)}
        if any({condition(r) for r in group} != expected for group in by_trial.values()):
            raise ValueError('condition grid differs from declared protocol')
    for r in rows:
        if abs(number(r, 'activation_s')+number(r, 'remaining_s')-manifest['swing_s']) > 1e-10:
            raise ValueError('changed touchdown clock')
        if r['algorithm_accept'] == '1' and any(r[k] != '1' for k in (
                'plan_pass','activation_pass','curve_safe','terminal_preserved','waiting_safe','delay_allowed',
                'initial_compatible','terminal_compatible')):
            raise ValueError('accepted trial bypassed a required offline gate')
        if r['experiment'] == 'delay':
            ell = number(r, 'delay_s')
            ep = manifest['position_uncertainty_m']+ell*manifest['velocity_uncertainty_m_s']+.5*ell**2*manifest['disturbance_m_s2']
            ev = manifest['velocity_uncertainty_m_s']+ell*manifest['disturbance_m_s2']
            if abs(ep-number(r, 'ep_bound')) > 1e-10 or abs(ev-number(r, 'ev_bound')) > 1e-10:
                raise ValueError('Eq.34 propagation mismatch')
            if r['method'] == 'activation_clock' and (number(r,'prediction_p_error') > ep+1e-9 or number(r,'prediction_v_error') > ev+1e-9):
                raise ValueError('controlled residual exceeds declared Eq.34 model')


# 函数功能：汇总真实 Gazebo 通过比例，检查同一格的 trial 身份唯一且在指定采样范围内。
def execution_rates(execution, replicates=10):
    observed=[];seen=set()
    for row in execution:
        if row['execution_observed']!='True':
            continue
        trial=int(row['trial'])
        key=(round(number(row,'height_m'),8),round(number(row,'requested_remaining_s'),8),trial)
        if not 0<=trial<replicates or key in seen:
            raise ValueError(f'Gazebo cells require distinct trial IDs 0..{replicates-1}')
        seen.add(key)
        observed.append(dict(row,remaining_s=row['requested_remaining_s']))
    return aggregate(observed,['height_m','remaining_s'],['execution_success'])


# 函数功能：将非空统计结果按首行字段写入 CSV。
def write_csv(path, rows):
    if not rows:
        return
    with path.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)


# 函数功能：核对离线网格并可选接入 Gazebo 通过表，绘制三组机制图和分组源表，保存统计范围。
def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data', type=Path, required=True)
    p.add_argument('--figure', type=Path, required=True)
    p.add_argument('--source-output', type=Path, help='CSV tables; defaults to DATA/analysis')
    p.add_argument('--execution', type=Path, help='Gazebo crossing sweep execution.csv; no IK/WBC success gate')
    p.add_argument('--execution-replicates', type=int, default=10, help='Gazebo 每格有效样本目标；离线样本数读取 manifest')
    args = p.parse_args()
    if args.execution_replicates < 1:
        p.error('execution-replicates must be positive')
    source_output=args.source_output or args.data/'analysis'
    source_output.mkdir(parents=True,exist_ok=True)
    with (args.data/'trials.csv').open() as f:
        rows = list(csv.DictReader(f))
    manifest = json.loads((args.data/'manifest.json').read_text())
    validate(rows, manifest)
    execution=[]
    if args.execution:
        with args.execution.open() as stream:
            execution=list(csv.DictReader(stream))
    engines={row.get('engine','gazebo').lower() for row in execution}
    if len(engines)>1:
        raise ValueError('Execution figure must contain exactly one simulator engine')
    execution_engine='MuJoCo' if engines=={'mujoco'} else 'Gazebo'
    args.figure.mkdir(parents=True,exist_ok=True)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    skill = Path(os.environ.get('NATURE_FIGURE_SKILL', str(Path.home()/'.codex/skills/nature-figure')))/'scripts'
    sys.path.insert(0, str(skill))
    from audit_panel_alignment import require_matplotlib_panel_alignment
    plt.rcParams.update({'font.family':'sans-serif', 'font.sans-serif':['DejaVu Sans'],
                         'font.size':8, 'axes.titlesize':9,
                         'svg.fonttype':'none', 'axes.spines.top':False,
                         'axes.spines.right':False, 'legend.fontsize':7})

    # 函数功能：在内存中检查面板对齐，只导出 PNG 和可编辑 SVG，不生成 PDF 或日志。
    def save(fig, name):
        fig.canvas.draw()
        require_matplotlib_panel_alignment(fig, tolerance_pt=1.5,
                                           gutter_tolerance_pt=1.5, strict=True,exclude_axes=tuple(ax for ax in fig.axes if ax.get_label()=='rate_colorbar'))
        fig.savefig(args.figure/(name+'.svg'))
        fig.savefig(args.figure/(name+'.png'), dpi=600)
        plt.close(fig)

    heat = [r for r in rows if r['experiment'] == 'heatmap']
    if heat:
        grouped = aggregate(heat, ['height_m','remaining_s'], ['plan_pass','algorithm_accept'])
        # The execution intervention is requested reveal time. Some successful
        # trials need no mid-swing update and have no activation event. Retain
        # them in the denominator instead of selecting only updates that ran.
        execution_groups=execution_rates(execution,args.execution_replicates)
        write_csv(source_output/'execution_source.csv',execution_groups)
        write_csv(source_output/'execution_trials.csv',execution)
        write_csv(source_output/'feasibility_source.csv', grouped)
        heights = sorted({number(r,'height_m') for r in heat})
        times = sorted({number(r,'remaining_s') for r in heat})
        fig, axes = plt.subplots(1,3,figsize=(9,3.8))
        fig.subplots_adjust(left=.07,right=.88,bottom=.25,top=.85,wspace=.48)
        for i, metric in enumerate(('plan_pass','algorithm_accept','execution_success')):
            matrix = np.full((len(heights),len(times)),np.nan)
            for r in (execution_groups if i==2 else grouped):
                hi=min(range(len(heights)),key=lambda j:abs(heights[j]-number(r,'height_m')))
                ti=min(range(len(times)),key=lambda j:abs(times[j]-number(r,'remaining_s')))
                if abs(heights[hi]-number(r,'height_m'))>1e-8 or abs(times[ti]-number(r,'remaining_s'))>1e-8:
                    raise ValueError('Gazebo cell lies outside mechanism heatmap')
                # Gazebo 预览使用每格已有有效样本作分母；缺样不补零，无观测才留灰。
                target=args.execution_replicates if i==2 else manifest['replicates']
                if (i==2 and r['n']>0) or r['n']==target:
                    matrix[hi,ti]=r[metric]
            # Fixed [0,1] sequential scale; missing execution data stays grey.
            cmap = plt.get_cmap('viridis').copy(); cmap.set_bad('.9')
            im=axes[i].imshow(matrix,origin='lower',aspect='equal',interpolation='nearest',vmin=0,vmax=1,cmap=cmap)
            axes[i].grid(False)
            axes[i].set_xticks(range(len(times)),[f'{t*1000:.0f}' for t in times],
                              rotation=45,ha='right',rotation_mode='anchor')
            axes[i].set_yticks(range(len(heights)),[f'{h*100:.0f}' for h in heights])
            axes[i].set_xlabel('Requested time at reveal (ms)' if i==2 else 'Remaining swing time (ms)')
            axes[i].set_title(['a  Plan pass','b  Offline admission',f'c  {execution_engine} passage'][i])
        axes[0].set_ylabel('Obstacle height (cm)')
        counts=[r['n'] for r in execution_groups]
        sample_label=f"n = {min(counts)}–{max(counts)} per cell; {sum(counts)} trials" if counts else 'No observed trials'
        axes[2].set_title(f'c  {execution_engine} passage (observed)\n'+sample_label)
        cax=fig.add_axes([.905,.30,.015,.48],label='rate_colorbar')
        cax.grid(False)
        colorbar=fig.colorbar(im,cax=cax,ticks=np.linspace(0,1,6))
        colorbar.ax.set_yticklabels(['0%','20%','40%','60%','80%','100%']);colorbar.set_label('Pass rate',labelpad=5)
        fig.text(.07,.04,f"Offline: {manifest['replicates']} trials/cell. {execution_engine}: available samples (target {args.execution_replicates}/cell). Grey: no observations.",fontsize=8)
        save(fig,'remaining_time_feasibility')

    delay = [r for r in rows if r['experiment'] == 'delay']
    if delay:
        summary = aggregate(delay, ['method','delay_s'], ['set_violation','algorithm_accept','correct_rejection'])
        write_csv(source_output/'delay_source.csv', summary)
        fig, axes = plt.subplots(2,3,figsize=(7.2,5.6))
        fig.subplots_adjust(left=.10,right=.98,bottom=.13,top=.88,wspace=.58,hspace=.8)
        titles = ['a  Position error','b  Velocity error','c  Error-set violation',
                  'd  Terminal retention','e  Offline acceptance','f  Invalid-attempt rejection']
        labels = ['Position error (mm)','Velocity error (m/s)','Violation fraction',
                  'Terminal retention fraction','Acceptance fraction','Rejection fraction']
        terminal_rows = []
        for method,color,style,label in [('request_clock','#b86c45','--','A: Request clock'),('activation_clock','#286f9f','-','B: Activation clock')]:
            points = sorted({number(r,'delay_s') for r in delay})
            for panel,metric in enumerate(('prediction_p_error','prediction_v_error','set_violation','planned_terminal_preserved','algorithm_accept','correct_rejection')):
                ax = axes.flat[panel]; centres=[]; low=[]; high=[]
                for d in points:
                    group = [r for r in delay if r['method']==method and number(r,'delay_s')==d]
                    if panel in (3,5):
                        # Retention is conditional on a planned candidate; rejection
                        # is conditional on a violated assumed set or transport age.
                        group = [r for r in group if r['plan_pass']=='1'] if panel==3 else [r for r in group if r['set_violation']=='1' or r['delay_allowed']=='0']
                        terminal_rows.append(dict(method=method,delay_s=d,panel=panel,denominator=len(group)))
                    values = np.array([number(r,metric) for r in group])
                    if panel==0: values=values*1000
                    if not len(values): centres.append(np.nan);low.append(np.nan);high.append(np.nan);continue
                    if panel<2:
                        centres.append(np.median(values));low.append(np.quantile(values,.1));high.append(np.quantile(values,.9))
                    else:
                        centres.append(float(np.mean(values)));ci=wilson(int(sum(values)),len(values));low.append(ci[0]);high.append(ci[1])
                x=np.array(points)*1000
                ax.plot(x,centres,style,color=color,label=label)
                ax.fill_between(x,low,high,color=color,alpha=.14)
            axes.flat[0].legend(loc='lower left',bbox_to_anchor=(0,1.18),ncol=2)
        for panel,ax in enumerate(axes.flat):
            ax.set_title(titles[panel],loc='left');ax.set_xlabel('Injected transport delay (ms)');ax.set_ylabel(labels[panel]);ax.grid(alpha=.18)
            if panel>=2: ax.set_ylim(-.05,1.05)
        for panel,key,scale in ((0,'ep_bound',1000),(1,'ev_bound',1)):
            points=sorted({number(r,'delay_s') for r in delay})
            bound=[number(next(r for r in delay if number(r,'delay_s')==d),key)*scale for d in points]
            axes.flat[panel].plot(np.array(points)*1000,bound,':',color='.2')
        write_csv(source_output/'delay_conditional_denominators.csv',terminal_rows)
        fig.text(.10,.025,'Errors: median and 10–90% range; dotted: Eq. (34). Rates: descriptive Wilson 95% intervals.\nKnown nominal input + bounded residual replay; injected delay excludes measured solver wall time.',fontsize=7)
        save(fig,'planning_delay_activation')

    hermite=[r for r in rows if r['experiment']=='hermite']
    if hermite:
        write_csv(source_output/'hermite_rates.csv',aggregate(hermite,['eta'],['plan_pass','algorithm_accept']))
        write_csv(source_output/'hermite_stratified_rates.csv',aggregate(
            hermite,['height_m','remaining_s','eta'],['plan_pass','algorithm_accept']))
        fig,axes=plt.subplots(2,3,figsize=(7.2,5.6))
        fig.subplots_adjust(left=.10,right=.98,bottom=.13,top=.88,wspace=.58,hspace=.8)
        fields=['geometric_margin_m','velocity_bound','acceleration_bound','jerk_bound','algorithm_accept','evaluation_cost']
        titles=['a  Geometric margin','b  Velocity burden','c  Acceleration burden','d  Jerk burden','e  Candidate acceptance','f  Evaluation cost']
        ylabels=['Slack (mm)','Upper bound (m/s)','Upper bound (m/s²)','Upper bound (m/s³)','Acceptance fraction','Dimensionless cost']
        source=[]
        for panel,(ax,key) in enumerate(zip(axes.flat,fields)):
            etas=sorted({number(r,'eta') for r in hermite})
            for prefix,color,style,label in [('', '#286f9f','-','Optimized'),('raw_','#b86c45','--','Raw Hermite')]:
                if panel==4 and prefix:continue
                centres=[];low=[];high=[]
                for eta in etas:
                    group=[r for r in hermite if number(r,'eta')==eta]
                    values=np.array([number(r,prefix+key) for r in group]);values=values[np.isfinite(values)]
                    if panel==0:values=values*1000
                    if panel==4:
                        centre=rate(group,key);lo,hi=wilson(round(centre*len(group)),len(group))
                    elif len(values):centre=float(np.median(values));lo,hi=np.quantile(values,[.1,.9])
                    else:centre=lo=hi=np.nan
                    centres.append(centre);low.append(lo);high.append(hi)
                    source.append(dict(metric=prefix+key,eta=eta,n_attempted=len(group),n_available=len(values),centre=centre,low=lo,high=hi))
                ax.plot(etas,centres,style,color=color,label=label);ax.fill_between(etas,low,high,color=color,alpha=.14)
            ax.set_title(titles[panel],loc='left');ax.set_xlabel('Correction ratio η = δ / T');ax.set_ylabel(ylabels[panel]);ax.grid(alpha=.18)
            if panel in (1,2,3):
                ax.axhline(manifest[['velocity_limit','acceleration_limit','jerk_limit'][panel-1]],ls=':',color='.2')
                ax.set_yscale('symlog',linthresh=1)
                ax.set_ylim(bottom=0)
            if panel==5:
                ax.set_yscale('symlog',linthresh=.01)
                ax.set_ylim(bottom=0)
            if panel==4:ax.set_ylim(-.05,1.05)
        axes.flat[0].legend(loc='lower left',bbox_to_anchor=(0,1.18),ncol=2)
        write_csv(source_output/'hermite_metrics_source.csv',source)
        fig.text(.10,.025,'Metrics: median and 10–90% range of constructed candidates, including rejected candidates.\nAcceptance: all attempts, descriptive Wilson 95% interval. Cost is a declared evaluation functional, not the QP objective.',fontsize=7)
        save(fig,'hermite_duration_feasibility')



if __name__=='__main__':
    main()
