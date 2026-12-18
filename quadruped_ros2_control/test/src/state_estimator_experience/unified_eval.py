"""Paired online ablation. All shadows must be valid at every matched stamp."""
from pathlib import Path
import re
import sys
import numpy as np

from ablation import save
from height_eval import coordinates
from metrics import evaluate, FIELDS, sustained_low
from stress import CASES

TYPES = ['enhanced_eskf','invariant_ekf','iterated_ekf','ukf','eskf_mean','opeskf']
NAMES = ['ESKF','InEKF','IterEKF','UKF','MEAN','OPESKF']
FLAT = ['straight','left','right','circle','curve']
ROUTES = [*FLAT,'slippery',*CASES]
GROUPS = {'flat':FLAT, 'slippery':['slippery'], 'stress':CASES, 'all':ROUTES}


def validate_packet(t, packet):
    if (packet.shape != (len(t),133) or not np.isfinite(packet).all()
            or not np.all(packet[:,0]==36) or not np.allclose(np.diff(t),.005)):
        raise ValueError('Invalid packet or missing samples')
    views = packet[:,13:].reshape(len(t),12,10)
    if not np.all(views[:,:,7] == packet[:,1:2]):
        raise ValueError('Contact mode mismatch')
    if not np.all(views[t>=0,:,8] == [0]*8+[1]*4):
        raise ValueError('Missing MPC force branch')
    if np.any(views[:,::2,9]) or np.any(views[t>=0,1::2,9].max(axis=0)<=0):
        raise ValueError('STA switch mismatch')
    if not np.allclose(np.linalg.norm(views[:,:,3:7],axis=2),1.,atol=1e-6):
        raise ValueError('Invalid attitude')
    return views


def read_trial(folder,route,solo=None,*,allow_low_base=False):
    base=folder/route
    log=base.with_suffix('.log').read_text(errors='replace')
    cfg=(folder/'share/cyberdog_description/config/ocs2/task.info').read_text()
    yaml=(folder/'share/cyberdog_description/config/gazebo.yaml').read_text()
    def setting(name):
        return re.search(rf'(?m)^ +{name} +([^\s]+)',cfg)[1]
    if (base.with_suffix('.subscribers').read_text().splitlines()!=['flat_trial']
            or 'Switch to gait: trot' not in log or 'synchronous_simulation_mpc: true' not in yaml
            or float(setting('contactProcessNoise'))!=.48 or setting('supportTransition')!='0'
            or setting('estimateTerrain')!='true' or setting('useSTA')!=('true' if solo else 'false')):
        raise ValueError('Unexpected configuration or ground truth subscription')
    raw=coordinates(np.load(base.with_suffix('.npy')),np.array([float(setting(k)) for k in ('initialX','initialY')]))
    duration=float(base.with_suffix('.duration').read_text())
    if 'Switched from OCS2 State to passive' in log or (not allow_low_base and sustained_low(raw[raw[:,0]>=0]) is not None):
        raise ValueError('Unstable primary')
    if solo:
        if f'Using {solo} estimator' not in log or 'ESKF motion mask=31 shadow=0' not in log:
            raise ValueError('Unexpected controller')
        return evaluate(raw,duration)
    labels=re.findall(r'Unified (\w+) STA=(\d)',log)
    if (labels!=[(name,flag) for name in TYPES for flag in '01'] or
            log.count('ESKF motion mask=31 shadow=1')!=12 or 'ESKF variant A shadow=0' not in log):
        raise ValueError('Unexpected comparison order')
    packet=np.load(base.with_suffix('.unified.npy'))
    views=validate_packet(raw[:,0],packet)
    poses={name+suffix:views[:,2*i+j,:7] for i,name in enumerate(NAMES)
           for j,suffix in enumerate(['','+STA'])}
    poses.update(KF=packet[:,6:13],A=raw[:,8:])
    return raw,duration,poses


def score(folder,route):
    data,duration,poses=read_trial(folder,route)
    return [dict(route=route,method=name,**evaluate(np.column_stack([data[:,:8],pose]),duration))
            for name,pose in poses.items()]


def plot(folder,route,dest):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    raw,duration,poses=read_trial(folder,route)
    keep=(raw[:,0]>=0)&(raw[:,0]<=duration)
    t,gt=raw[keep,0],raw[keep,1:4]
    fig,axes=plt.subplots(2,2,figsize=(12,6.5),layout='constrained',
                          gridspec_kw={'width_ratios':[1,1.6]})
    fig.suptitle(f'CyberDog   /   {route.title()}   /   same 200 Hz trajectory',weight='bold')
    for j,(xy,err) in enumerate(axes):
        for i,name in enumerate(NAMES):
            p=poses[name+['','+STA'][j]][keep,:3]
            style=dict(label=name,color=plt.cm.tab10(i),lw=1.4,ls='--' if i in [1,3] else '-')
            xy.plot(*p[:,:2].T,**style)
            err.plot(t,1000*np.linalg.norm(p-gt,axis=1),**style)
        xy.plot(*gt[:,:2].T,':',color='black',lw=1.6,label='Gazebo')
        xy.set_aspect('equal',adjustable='datalim')
        xy.set(xlabel='x (m)',ylabel='y (m)',title=['STA off','STA on'][j])
        err.set(xlabel='Time (s)',ylabel='3D error (mm)',ylim=(0,None))
        for ax in (xy,err):
            ax.grid(alpha=.22)
            ax.spines[['top','right']].set_visible(False)
    limit=max(ax.get_ylim()[1] for ax in axes[:,1])
    for ax in axes[:,1]:
        ax.set_ylim(0,limit)
    axes[0,1].legend(ncol=3,loc='lower center',bbox_to_anchor=(.5,1.),frameon=False)
    axes[0,0].legend(handles=[axes[0,0].lines[-1]],frameon=False,loc='upper left')
    fig.savefig(dest/(route+'.png'),dpi=130)
    plt.close(fig)


def analyze(root,dest):
    dest.mkdir(parents=True,exist_ok=True)
    rows=[]
    for route in ROUTES:
        folder=root/route/'compare'
        rows.extend(score(folder,route))
        plot(folder,route,dest)
    save(dest/'metrics.csv',rows)
    summary=[]
    for group,routes in GROUPS.items():
        for name in dict.fromkeys(row['method'] for row in rows):
            sub=[r for r in rows if r['route'] in routes and r['method']==name]
            summary.append(dict(group=group,method=name,**{k:np.mean([r[k] for r in sub]) for k in FIELDS}))
    save(dest/'summary.csv',summary)
    paired=[]
    for route in ROUTES:
        table={r['method']:r for r in rows if r['route']==route}
        for name in NAMES:
            paired.append(dict(route=route,method=name,**{k:table[name+'+STA'][k]-table[name][k] for k in FIELDS}))
    save(dest/'sta_delta.csv',paired)
    if (root/'solo').exists():
        trials=[]
        for kind in TYPES:
            folder=root/'solo'/kind/'sta'
            trials.append(dict(method=kind,**read_trial(folder,'friction',kind)))
        save(dest/'solo.csv',trials)


if __name__=='__main__':
    analyze(*map(Path,sys.argv[1:]))
