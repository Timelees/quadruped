"""Plot recorded runs from the workspace root after course_report.py."""
import sys
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.spines.top':False,
                     'axes.spines.right':False,'axes.edgecolor':'#97a8b5',
                     'text.color':'#19354b','axes.labelcolor':'#19354b'})
fig,(a,b,c)=plt.subplots(3,1,figsize=(10,8.6),height_ratios=[1.2,1,1])
fig.subplots_adjust(top=.89,bottom=.08,left=.1,right=.96,hspace=.55)
fig.text(.10,.945,'固定 D430 视角下的楼梯通行与落足诊断',fontsize=17,weight='bold')
sx=np.r_[0,2.25+.3*np.arange(7),6.35+.3*np.arange(7),10.8]
sz=np.r_[0,np.arange(1,8),np.arange(6,-1,-1),0]*.1
a.fill_between(sx,sz,step='post',color='#dce4ea')
for i,arg in enumerate(sys.argv[1:]):
    d=Path(arg)
    g=np.loadtxt(d/'Ground_Truth.csv',delimiter=',')
    stats=json.loads((d/'course.json').read_text())
    seed=json.loads((d/'trial.json').read_text())['command'][-1].split('=')[-1]
    mask=g[:,1]>=0
    if stats['tilt35_s'] is not None:
        mask &= g[:,1]<=stats['tilt35_s']
    color=['#cd571a','#126084','#00977c','#7959a0','#6d852c'][i]
    label=('基线' if i==0 else '调整后')+' '+seed
    a.plot(g[mask,2],g[mask,4],lw=1.6,color=color,label=label)
    if stats['tilt35_s'] is not None:
        a.scatter(g[mask,2][-1],g[mask,4][-1],marker='X',s=55,color=color,zorder=5)
    b.plot(range(1,8),[r[1] for r in stats['down']],marker='o',ms=4,color=color,lw=1.5,label=label)
a.set(xlim=(0,10.6),ylim=(0,1.25),xlabel='Gazebo 前进位置 (m)',ylabel='机身高度 (m)')
a.legend(loc='upper left',ncol=4,frameon=False,fontsize=9)
a.set_title('机身轨迹，失稳场次截至倾角首次超过 35°',loc='left',fontsize=11)
b.axhspan(80,120,color='#daefe6',alpha=.7,zorder=-1)
b.set(xticks=np.arange(1,8),xlabel='下行台阶编号',ylabel='落差中位数 (mm)')
b.set_title('前方 0.35–0.85 m 的踏面高差，绿色区间为 100 ± 20 mm',loc='left',fontsize=11)
d=Path('results/full_2')
w=np.load(d/'wbc.npy')
g=np.loadtxt(d/'Ground_Truth.csv',delimiter=',')
time=w[:,78]-g[0,0]/1e9-6
c.plot(time,w[:,74]*1000,color='#126084',ls='--',label='右后足参考高度')
c.plot(time,w[:,68]*1000,color='#cd571a',label='右后足反馈高度')
c.set(xlim=(16.29,16.62),ylim=(0,205),xlabel='前进指令后的时间 (s)',ylabel='足心高度 (mm)')
c.set_title('上楼失稳样本，右后足未在第一级建立支撑',loc='left',fontsize=11)
c.legend(frameon=False,loc='upper right')
for ax in (a,b,c):
    ax.grid(axis='y',lw=.6,color='#dde5ea')
    ax.set_axisbelow(True)
for ext in ('svg','png'):
    fig.savefig('results/stair_course.'+ext,dpi=175)
