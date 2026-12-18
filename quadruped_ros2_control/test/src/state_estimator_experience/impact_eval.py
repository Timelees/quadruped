"""Offline paired impact comparison and common-success closed-loop summary."""
from pathlib import Path
import re
import sys

import numpy as np

from ablation import load, save
from height_eval import coordinates
from metrics import evaluate, FIELDS, DURATIONS, rotation
from stress import CASES
import support_eval

KEYS = FIELDS + ['z_rmse']


def paired(file):
    folder = file.parent
    route = file.name.split('.')[0]
    seed = (folder/'seed.txt').read_text().strip()
    cfg = (folder/'share/cyberdog_description/config/ocs2/task.info').read_text()
    def setting(key):
        return re.search(r'(?m)^ +'+key+r' +(\S+)', cfg)[1]
    log = (folder/f'{route}.log').read_text(errors='replace')
    if (setting('compareImpact') != 'true' or setting('estimateTerrain') != 'true'
            or setting('followSupport') != 'false' or 'ESKF primary terrain state=1' not in log
            or re.findall(r'ESKF impact ([AF]) robust=(\d)', log) !=
            [('A','0'),('A','1'),('F','0'),('F','1')]):
        raise ValueError(f'Unexpected configuration {file}')
    seconds = float((folder/f'{route}.duration').read_text())
    if route=='push':
        import json
        on, off = json.loads((folder/'push.pulse').read_text())
        if not (5 <= on <= 5.05 and .149 <= off-on <= .18):
            raise ValueError('Unexpected push timing')
    if setting('localHeight') != 'false':
        raise ValueError('KF reference must use fixed floor')
    info = dict(run=folder.parent.name, route=route, seed=seed, control=setting('robustTouchdown'))
    raw = coordinates(np.load(folder/f'{route}.npy'),
                      np.array([float(setting('initialX')),float(setting('initialY'))]))
    mask = (raw[:,0]>=0)&(raw[:,0]<=seconds)
    info['min_z'] = raw[mask,3].min()
    try:
        load(folder, route, seconds)
    except ValueError as e:
        if not str(e).startswith('Unstable run'):
            raise
        status = 'passive' if 'Switched from OCS2 State to passive' in log else 'low'
        return dict(**info,status=status), [], {}
    aux = np.load(file)
    if aux.shape != (len(raw),64) or not np.isfinite(aux).all():
        raise ValueError(f'Invalid impact data {file}')
    rows, curves = [], {}
    poses = [('KF','fixed',np.load(folder/f'{route}.variants.npy')[:,:7])]
    poses.extend((mode,'impact' if j%2 else 'state',aux[:,16*j:16*j+7])
                 for j, mode in enumerate('AAFF'))
    for mode, model, pose in poses:
        data = np.column_stack([raw[:,:8],pose])
        values = evaluate(data,seconds)
        w = data[mask]
        curves[mode,model] = w
        error = w[:,8:11] - w[:,1:4]
        heading = rotation(w[:,4:8])[:,:2,0]
        yaw = np.arctan2(heading[:,1], heading[:,0])
        # Fixed 100 ms world-frame horizontal error change, independent of the 1 m RPE.
        t = w[:,0]
        starts = t[t+.1<=t[-1]]
        later = np.column_stack([np.interp(starts+.1,t,axis) for axis in error[:,:2].T])
        jump = np.linalg.norm(later-error[:len(starts),:2],axis=1)
        along = np.cos(yaw)*error[:,0] + np.sin(yaw)*error[:,1]
        lateral = -np.sin(yaw)*error[:,0] + np.cos(yaw)*error[:,1]
        rows.append(dict(**info,mode=mode,model=model,status='ok',
                         **{k:values[k] for k in FIELDS},
                         z_rmse=np.sqrt(np.mean(error[:,2]**2)),
                         forward_rmse=np.sqrt(np.mean(along**2)),
                         lateral_rmse=np.sqrt(np.mean(lateral**2)),
                         final_x=error[-1,0], final_y=error[-1,1],
                         max_xy_change_100ms=jump.max(), start_s=starts[jump.argmax()]))
    return dict(**info,status='ok'), rows, curves


def plot(path, curves, label):
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3,1,figsize=(10,7.5),layout='constrained')
    xy, pos, z = axes
    w = next(iter(curves.values()))
    xy.plot(w[:,1], w[:,2], color='black', lw=2.6, label='Gazebo')
    for (mode,model), w in curves.items():
        err = (w[:,8:11]-w[:,1:4])*1000
        kw = dict(color='#1266a2' if mode=='A' else '#cb5016',
                  ls='-' if model=='impact' else '--',lw=1.2,label=f'{mode} {model}')
        if mode=='KF':
            kw = dict(color='#568651',lw=1.,label='KF')
        xy.plot(w[:,8],w[:,9],**kw)
        pos.plot(w[:,0],np.linalg.norm(err,axis=1),**kw)
        z.plot(w[:,0],err[:,2],**kw)
    xy.set(xlabel='X (m)',ylabel='Y (m)')
    pos.set(ylabel='3D error (mm)')
    z.set(xlabel='Time (s)',ylabel='Z error (mm)')
    for ax in axes:
        ax.grid(alpha=.2)
        ax.margins(x=.01)
    fig.suptitle(label+'    |    A = ESKF     F = ESKF + STA',fontsize=14)
    xy.legend(ncol=6,loc='best',fontsize=9)
    fig.savefig(path,dpi=145)
    plt.close(fig)


def summarize(rows, group):
    kf = [r for r in rows if r['mode']=='KF']
    if kf:
        yield dict(group=group,mode='KF',model='fixed',n=len(kf),
                   **{k:np.mean([r[k] for r in kf]) for k in KEYS})
    for mode in 'AF':
        by_model = {}
        for model in ('state','impact'):
            by_model[model] = {(r['seed'], r['route']): r for r in rows
                               if r['mode']==mode and r['model']==model and r['status']=='ok'}
        common = sorted(by_model['state'].keys() & by_model['impact'].keys())
        if not common:
            continue
        for model, runs in by_model.items():
            yield dict(group=group, mode=mode, model=model, n=len(common),
                       **{k:np.mean([runs[id_][k] for id_ in common]) for k in KEYS})


def plot_changes(out, rows):
    """Show the direction and scale of each within-run change."""
    import matplotlib.pyplot as plt
    matches = {(r['route'],r['seed'],r['mode'],r['model']):r for r in rows}
    trials = sorted({k[:2] for k in matches})
    if not trials:
        return
    fig, axes = plt.subplots(1,2,figsize=(10,1.8+.42*len(trials)),sharey=True,
                             layout='constrained')
    y = np.arange(len(trials))
    for ax, field in zip(axes,['ATE_pos','RPE_pos']):
        ax.axvline(0,color='#555555',lw=.9)
        for mode, offset, color in [('A',-.17,'#1266a2'),('F',.17,'#cb5016')]:
            delta = [1000*(matches[(*k,mode,'impact')][field]-matches[(*k,mode,'state')][field])
                     for k in trials]
            ax.barh(y+offset,delta,.29,color=color,label='ESKF' if mode=='A' else 'ESKF + STA')
        ax.grid(axis='x',alpha=.2)
        ax.set_xlabel(field.replace('_',' ')+' change (mm)')
    axes[0].set_yticks(y,[f'{r} / {s}' for r,s in trials])
    axes[0].invert_yaxis()
    axes[1].legend(loc='best',fontsize=8)
    fig.suptitle('Impact weighting minus baseline   |   negative = lower error')
    fig.savefig(out/'changes.png',dpi=145)
    plt.close(fig)


def main(closed, root, out):
    records = support_eval.main(closed,out)
    summary = list(summarize([r for r,_ in records],'closed_uneven'))
    rows, attempts = [], []
    used = set()
    for file in sorted(root.glob('*/compare/*.impact.npy')):
        status, values, curves = paired(file)
        attempts.append(status)
        if curves:
            key = status['route'],status['seed']
            if key in used:
                raise ValueError(f'Duplicate successful trial {key}')
            used.add(key)
            rows.extend(values)
            plot(out/f'{key[0]}_{key[1]}.png',curves,f'{key[0]}  /  seed {key[1]}')
    save(out/'attempts.csv',attempts)
    save(out/'paired.csv',rows)
    plot_changes(out,rows)
    groups = {'uneven': ['uneven'], 'flat': DURATIONS,
              'other': [case for case in CASES if case != 'uneven']}
    for group, routes in groups.items():
        summary.extend(summarize([r for r in rows if r['route'] in routes], 'paired_'+group))
    save(out/'summary.csv',summary)
    for r in summary:
        print(r['group'],r['mode'],r['model'],r['n'],*[round(r[k]*1000,3) for k in KEYS])


if __name__=='__main__':
    main(*map(Path,sys.argv[1:]))
