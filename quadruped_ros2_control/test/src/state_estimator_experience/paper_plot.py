"""Matched XY tracks and Euclidean errors for each ablation group."""
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from paper_eval import MODEL, ONLINE, FLAT, CASES


def plot(source, dest, route):
    data = np.load(source/(route+'.npz'))
    t, gt = data['t'], data['truth'][:,:3]
    fig,axes = plt.subplots(2,2,figsize=(12,6.8),layout='constrained')
    fig.suptitle(f'{route.title()}   |   CyberDog   •   Gazebo   •   seed 42',weight='bold')
    for row,labels,title in zip(axes,[MODEL,ONLINE],['Foot position update','Controller estimators']):
        xy,err = row
        for i,name in enumerate(labels):
            p = data[name][:,:3]
            style = dict(label=name,color=plt.cm.tab10(i),lw=1.2,ls='--' if i in (2,4,6) else '-')
            xy.plot(*p[:,:2].T,**style)
            err.plot(t,np.linalg.norm(p-gt,axis=1)*1000,**style)
        xy.plot(*gt[:,:2].T,color='#192733',lw=1.5,ls=':',label='Gazebo')
        xy.legend(fontsize=8,ncol=5,loc='upper center',bbox_to_anchor=(.5,-.22),frameon=False)
        xy.set(title=title,xlabel='x (m)',ylabel='y (m)')
        xy.set_aspect('equal',adjustable='datalim')
        err.set(title='3D position error relative to Gazebo',xlabel='Time (s)',ylabel='Distance (mm)',ylim=(0,None))
        for ax in row:
            ax.grid(alpha=.2)
            ax.spines[['top','right']].set_visible(False)
    fig.savefig(dest/(route+'.png'),dpi=125)
    plt.close(fig)


if __name__=='__main__':
    for route in [*FLAT,'slippery',*CASES]:
        plot(Path(sys.argv[1]),Path(sys.argv[2]),route)
