"""Plot the first successful runs selected by compare.py."""
import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from metrics import MODES


def plot(folder, raw):
    with (folder/'matched.csv').open() as f:
        rows = list(csv.DictReader(f))
    routes = list(dict.fromkeys((r['route'],float(r['seconds'])) for r in rows))
    fig, axes = plt.subplots(2,len(routes),figsize=(3.3*len(routes),6),squeeze=False,
                             constrained_layout=True)
    for col,(route,seconds) in enumerate(routes):
        path, error = axes[:,col]
        path.set_title(f'{route.title()}  /  {float(seconds):g} s',loc='left',weight='bold')
        for mode,label,color in zip(MODES,['KF + GT','ESKF','ESKF + STA'],['#64748b','#007d87','#c4521e']):
            row = next(r for r in rows if (r['route'],float(r['seconds']),r['mode'])==(route,seconds,mode))
            a = np.load(raw/row['batch']/mode/(route+'.npy'))
            a = a[(a[:,0]>=0)&(a[:,0]<=float(seconds))][::5]
            path.plot(a[:,1],a[:,2],color=color,lw=1.6,label=label)
            path.plot(a[-1,1],a[-1,2],'.',color=color)
            error.plot(a[:,0],np.linalg.norm(a[:,1:4]-a[:,8:11],axis=1),color=color,lw=1.1)
        path.set_aspect('equal', adjustable='datalim')
        path.set_xlabel('World x (m)')
        error.set_xlabel('Time (s)')
        error.set_ylim(bottom=0)
        if col==0:
            path.set_ylabel('Ground truth y (m)')
            error.set_ylabel('Position error (m)')
            path.legend(fontsize=8,frameon=False,loc='upper left')
        for ax in (path,error):
            ax.grid(alpha=.2)
            ax.spines[['top','right']].set_visible(False)
    fig.savefig(folder/'trajectories.png',dpi=145)


if __name__ == '__main__':
    plot(Path(sys.argv[1]),Path(sys.argv[2]))
