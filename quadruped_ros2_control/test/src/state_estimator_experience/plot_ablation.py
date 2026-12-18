"""Render a static companion to the offline comparison viewer."""
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from ablation import CASES, DURATIONS, NAMES, load

plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,
                     'axes.spines.top':False,'axes.spines.right':False,
                     'axes.edgecolor':'#afc0cb','text.color':'#183347',
                     'xtick.color':'#456075','ytick.color':'#456075'})
colors = ['#637387','#0069b2','#e17207','#9b4e8b','#af3645','#5c58b7','#00846c','#222d3b']
labels = ['直线','左转','右转','圆形','曲线','低摩擦','质量失配','加计干扰','起伏地面','横推']


def render(root,out,stress):
    fig, axes = plt.subplots(5,2,figsize=(12,12))
    fig.subplots_adjust(left=.108,right=.98,top=.85,bottom=.06,hspace=.39,wspace=.16)
    fig.text(.04,.955,('干扰试验' if stress else '平地五条路线')+'   /   相对 Gazebo 真值的三维位置偏差',fontsize=20)
    fig.text(.04,.925,'纵轴为世界系位置误差的模（mm），保留初始偏差。每幅图独立缩放，F 与 G 大部分时间重合。',color='#456075')
    routes = dict.fromkeys(CASES,16) if stress else DURATIONS
    for i,(route,seconds) in enumerate(routes.items()):
        graph = load((root/route if stress else root)/'compare',route,seconds)[2]
        axes[i,0].set_ylabel(labels[5*stress+i],rotation=0,labelpad=32,va='center',color='#183347')
        for col,ax in enumerate(axes[i]):
            ax.set_xlim(0,seconds)
            ax.grid(color='#e4ebef')
            ax.locator_params(axis='y',nbins=4)
            if route=='push':
                ax.axvspan(5,5.15,color='#ffd376',alpha=.48)
            for j,name in enumerate(NAMES):
                if col and name=='KF':
                    continue
                y = np.linalg.norm(graph['error'][name],axis=1)
                ax.plot(graph['t'],y,label=name,color=colors[j],lw=2 if name=='F' else 1.3,
                        ls='--' if name=='G' else '-',alpha=.65 if name in 'CDE' else 1)
            if not col:
                ax.set_ylim(bottom=0)
            if i==4:
                ax.set_xlabel('时间（s）')
    axes[0,0].set_title('全部方案',loc='left')
    axes[0,1].set_title('放大查看 A–G',loc='left')
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.92),ncol=8,frameon=False)
    fig.savefig(out/('stress.png' if stress else 'flat.png'),dpi=155)
    plt.close(fig)


if __name__=='__main__':
    for stress in (False,True):
        render(Path(sys.argv[1]), Path(sys.argv[2]), stress)
