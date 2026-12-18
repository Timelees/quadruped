"""World trajectories and absolute / start-relative errors for matched KF, A, F."""
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from ablation import DURATIONS, CASES, FIELDS, load, save

plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':10,
                     'axes.spines.top':False,'axes.spines.right':False,
                     'axes.edgecolor':'#afc0cb','text.color':'#183347',
                     'xtick.color':'#456075','ytick.color':'#456075'})
LABELS = ['直线','左转','右转','圆形','曲线','低摩擦','质量失配','加计干扰','起伏地面','横推']
STYLES = [('KF','KF','#9852a3','-'),('A','ESKF','#db730e','--'),('F','ESKF + STA (F)','#008479','-')]


def plot(root, out, stress):
    routes = dict.fromkeys(CASES,16) if stress else DURATIONS
    fig, axes = plt.subplots(5,3,figsize=(14,12))
    fig.subplots_adjust(left=.082,right=.98,top=.86,bottom=.055,wspace=.22,hspace=.42)
    fig.text(.035,.952,('干扰试验' if stress else '平地路线')+'   /   估计位置与 Gazebo 真值',fontsize=21)
    fig.text(.035,.923,'左列按等比例绘制，轨迹接近时会重叠。中列保留起点偏差，右列扣除首帧平移偏差，仅用于观察漂移。',fontsize=12)
    results, relative = [], []
    for i,(route,seconds) in enumerate(routes.items()):
        folder = (root/route if stress else root)/'compare'
        rows = load(folder,route,seconds)[0]
        results.extend(row for row in rows if row['mode'] in ('KF','A','F'))
        raw = np.load(folder/(route+'.npy'))
        mask = (raw[:,0]>=0)&(raw[:,0]<=seconds)
        data = raw[mask]
        aux = np.load(folder/(route+'.variants.npy'))[mask]
        t,gt = data[:,0],data[:,1:4]
        track,err,drift = axes[i]
        track.set_ylabel(LABELS[i+5*stress],rotation=0,labelpad=30,va='center')
        for (key,name,color,ls),p in zip(STYLES,[aux[:,:3],data[:,8:11],aux[:,71:74]]):
            delta = (p-gt)*1000
            d = np.linalg.norm(delta-delta[0],axis=1)
            relative.append(dict(route=route,mode=key,start_mm=np.linalg.norm(delta[0]),
                                 relative_ATE_mm=np.sqrt(np.mean(d*d))))
            track.plot(*p[:,:2].T,color=color,lw=2.2,ls=ls,label=name)
            err.plot(t,np.linalg.norm(delta,axis=1),color=color,lw=1.45,ls=ls)
            drift.plot(t,d,color=color,lw=1.45,ls=ls)
        track.plot(*gt[:,:2].T,color='#172637',ls=(0,(4,5)),lw=1.35,label='Gazebo 真值')
        track.axis('equal')
        for ax in (err,drift):
            ax.set_xlim(0,seconds)
            if route=='push':
                ax.axvspan(5,5.15,color='#ffce63',alpha=.5)
        drift.set_ylim(bottom=0)
        for ax in axes[i]:
            ax.grid(color='#e5ebee')
            ax.locator_params(axis='y',nbins=4)
    for ax,title,xlabel in zip(axes[0],['世界系 XY 轨迹 · m','三维位置偏差 · mm','起步后相对漂移 · mm'],['X (m)','时间 (s)','时间 (s)']):
        ax.set_title(title,loc='left',fontsize=13)
        axes[-1,list(axes[0]).index(ax)].set_xlabel(xlabel)
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.916),ncol=4,frameon=False,fontsize=12)
    group = 'stress' if stress else 'flat'
    fig.savefig(out/f'tracks_{group}.png',dpi=150)
    plt.close(fig)
    means = []
    for name,_,_,_ in STYLES:
        values = [r for r in results if r['mode']==name]
        means.append(dict(group=group,mode=name,**{k:np.mean([r[k] for r in values]) for k in FIELDS}))
    return results,relative,means


if __name__=='__main__':
    root, out = map(Path,sys.argv[1:])
    out.mkdir(parents=True,exist_ok=True)
    for file,(flat,stress) in zip(['three.csv','origin.csv','means.csv'],zip(plot(root,out,False),plot(root,out,True))):
        save(out/file,flat+stress)
