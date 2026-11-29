#!/usr/bin/env python3
# 文件功能：绘制同条件、同编号种子的跨引擎闭环校准结果和固定选例的机身轨迹。
# 输入输出：--data 为批次根目录，读取两引擎 execution.csv 及 MuJoCo states；只导出 PNG/SVG 和 CSV。
# 证据范围：保留所有物理失败；校准一致性不等于成功率，也不自动批准替换论文图 c。
import argparse
import csv
from collections import defaultdict
from pathlib import Path
import sys

from run_mujoco_sweep import compare, save
from plot_paper_mechanisms import wilson


# 函数功能：读取一个完整 CSV 原始表，缺失输入直接报错。
def read(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


# 函数功能：仅按配对条件统计各引擎通过率、Wilson 区间和事件一致率，不删除失败或补齐缺样。
def summarize(pairs):
    groups=defaultdict(list)
    for row in pairs:
        groups[(float(row['height_m']),float(row['remaining_s']))].append(row)
    output=[]
    for (height,remaining),rows in sorted(groups.items()):
        item=dict(height_m=height,remaining_s=remaining,n=len(rows))
        for engine in ('gazebo','mujoco'):
            successes=sum(int(row[engine+'_pass']) for row in rows)
            low,high=wilson(successes,len(rows))
            item.update({engine+'_pass':successes/len(rows),engine+'_low':low,engine+'_high':high})
        item['agreement']=sum(int(row['agreement']) for row in rows)/len(rows)
        output.append(item)
    return output


# 函数功能：输出配对热图和事先固定的平地/2/8/10 cm 轨迹选例，并生成可复核统计源表。
def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data',type=Path,required=True)
    parser.add_argument('--figure',type=Path,required=True)
    args=parser.parse_args()
    raw=read(args.data/'mujoco_calibration/execution.csv')
    original=read(args.data/'gazebo_grid/execution.csv')
    pairs=compare(original,raw)
    if not pairs or len(pairs)!=len(raw):
        raise ValueError('校准样本必须全部有 Gazebo 同条件配对，且两侧均观测有效')
    keys=[(r['height_m'],r['remaining_s'],r['trial']) for r in pairs]
    if len(keys)!=len(set(keys)):
        raise ValueError('重复配对试次')
    source={(round(float(r['height_m']),8),round(float(r['requested_remaining_s']),8),int(r['trial'])):r for r in original}
    for row in pairs:
        reference=source[(round(float(row['height_m']),8),round(float(row['remaining_s']),8),int(row['trial']))]
        recorded=reference.get('seed','')
        if recorded and int(recorded)!=int(row['seed']):
            raise ValueError('同编号试次的已记录种子不一致，不能计为配对结果')
        row['gazebo_seed_recorded']=recorded
        row['seed_pair_verified']=int(bool(recorded))
    grouped=summarize(pairs)
    analysis=args.data/'analysis/mujoco_calibration';analysis.mkdir(parents=True,exist_ok=True)
    save(analysis/'paired_events.csv',pairs);save(analysis/'rates.csv',grouped)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    sys.path.insert(0,str(Path.home()/'.codex/skills/nature-figure/scripts'))
    from audit_panel_alignment import require_matplotlib_panel_alignment
    plt.rcParams.update({'font.family':'sans-serif','font.sans-serif':['DejaVu Sans'],
                         'font.size':8,'axes.titlesize':9,'svg.fonttype':'none',
                         'axes.spines.top':False,'axes.spines.right':False,'legend.frameon':False})
    args.figure.mkdir(parents=True,exist_ok=True)

    # 函数功能：检查最终面板几何后，仅保存用户要求的 PNG/SVG；QA 信息保存在内存。
    def export(fig,name):
        fig.canvas.draw()
        require_matplotlib_panel_alignment(fig,tolerance_pt=1.5,gutter_tolerance_pt=1.5,
            strict=True,json_out=f'/tmp/{name}.alignment.json',
            exclude_axes=tuple(ax for ax in fig.axes if ax.get_label()=='rate_colorbar'))
        fig.savefig(args.figure/(name+'.png'),dpi=600)
        fig.savefig(args.figure/(name+'.svg'))
        plt.close(fig)

    heights=[.02,.04,.06,.08,.10,.12];times=[.05,.10,.15,.20,.25,.30,.35]
    fig,axes=plt.subplots(1,2,figsize=(6.6,3.6))
    fig.subplots_adjust(left=.09,right=.86,bottom=.23,top=.86,wspace=.34)
    for ax,engine,title in zip(axes,('gazebo','mujoco'),('a  Gazebo paired reference','b  MuJoCo closed loop')):
        matrix=np.full((6,7),np.nan)
        for row in grouped:
            hi=min(range(6),key=lambda i:abs(heights[i]-row['height_m']))
            ti=min(range(7),key=lambda i:abs(times[i]-row['remaining_s']))
            if abs(heights[hi]-row['height_m'])>1e-8 or abs(times[ti]-row['remaining_s'])>1e-8:
                raise ValueError('校准样本超出声明条件网格')
            matrix[hi,ti]=row[engine+'_pass']
        cmap=plt.get_cmap('viridis').copy();cmap.set_bad('.9')
        image=ax.imshow(matrix,origin='lower',aspect='equal',vmin=0,vmax=1,interpolation='nearest',cmap=cmap)
        ax.set_xticks(range(7),[50,100,150,200,250,300,350],rotation=45,ha='right',rotation_mode='anchor')
        ax.set_yticks(range(6),[2,4,6,8,10,12]);ax.set_title(title)
        ax.set_xlabel('Requested time at reveal (ms)')
    axes[0].set_ylabel('Obstacle height (cm)')
    color=fig.add_axes([.90,.30,.018,.43],label='rate_colorbar')
    fig.colorbar(image,cax=color,ticks=[0,.5,1],label='Passage success rate')
    counts=[r['n'] for r in grouped];agreement=sum(int(r['agreement']) for r in pairs)
    verified=sum(r['seed_pair_verified'] for r in pairs)
    fig.text(.09,.075,f'{len(pairs)} matched trial IDs; n = {min(counts)}–{max(counts)} per cell; agreement = {agreement}/{len(pairs)}',fontsize=8)
    fig.text(.09,.025,f'Seed metadata verified for {verified}/{len(pairs)} reference trials; grey = unobserved',fontsize=7)
    export(fig,'mujoco_paired_calibration')

    # 固定选择 trial=0、请求 350 ms 的全部四组对照；不依据是否通过选择曲线。
    flat=read(args.data/'mujoco_flat_control/execution.csv')
    selected=[(args.data/'mujoco_flat_control',r) for r in flat if int(r['trial'])==0]
    selected += [(args.data/'mujoco_calibration',r) for h in (.02,.08,.10) for r in raw
                 if abs(float(r['height_m'])-h)<1e-8 and abs(float(r['requested_remaining_s'])-.35)<1e-8 and int(r['trial'])==0]
    if len(selected)!=4:
        raise ValueError('固定轨迹对照必须包含平地及 2/8/10 cm 的 trial=0、350 ms 记录')
    fig,axes=plt.subplots(1,2,figsize=(7.2,3.1))
    fig.subplots_adjust(left=.09,right=.97,bottom=.20,top=.78,wspace=.34)
    for (folder,row),color in zip(selected,('#777777','#0072B2','#D55E00','#009E73')):
        states=read(folder/row['state_file']);t=[float(r['sim_time']) for r in states]
        label=f"{float(row['height_m'])*100:.0f} cm ({row['simulator_result'].replace('_',' ')})"
        for ax,key in zip(axes,('base_x','base_z')):
            ax.plot(t,[float(r[key]) for r in states],color=color,lw=1,label=label)
        reveal=float(row['reveal_sim_s'])
        if float(row['height_m'])>0 and reveal>=0:
            i=min(range(len(t)),key=lambda i:abs(t[i]-reveal))
            for ax,key in zip(axes,('base_x','base_z')):
                ax.plot(t[i],float(states[i][key]),'o',color=color,ms=3)
    axes[0].axhline(-1.45,color='.7',ls='--',lw=.7)
    axes[1].axhline(.1,color='.7',ls='--',lw=.7)
    for ax in axes:ax.set_xlabel('Simulation time (s)')
    axes[0].set_ylabel('Body x (m)');axes[1].set_ylabel('Body height (m)')
    axes[0].set_title('a  Forward progression',loc='left');axes[1].set_title('b  Upright body support',loc='left')
    fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',ncol=2,fontsize=7,bbox_to_anchor=(.52,1.0))
    export(fig,'mujoco_closed_loop_traces')
    print(f'校准图：{len(pairs)} 配对，事件一致 {agreement}/{len(pairs)}；轨迹选例固定为 trial=0、350 ms')


if __name__=='__main__':main()
