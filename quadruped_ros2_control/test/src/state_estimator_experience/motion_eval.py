"""Compare F contact models on identical Gazebo timestamps and independent runs."""
import argparse
import json
import re
from pathlib import Path

import numpy as np
from ablation import load, save
from height_eval import coordinates
from metrics import FIELDS, DURATIONS, evaluate, sustained_low

MASKS = [1,2,4,7,15,23]
KEYS = FIELDS+['z_rmse']


def assess(file):
    folder = file.parent
    route = file.stem
    pair = folder.name=='compare'
    cfg = (folder/'share/cyberdog_description/config/ocs2/task.info').read_text()
    def setting(key):
        return re.search(r'(?m)^ +'+key+r' +(\S+)',cfg)[1]
    seconds = float(file.with_suffix('.duration').read_text())
    seed = int((folder/'seed.txt').read_text())
    log = file.with_suffix('.log').read_text(errors='replace')
    model = int(setting('contactMotion'))
    adaptive=bool(re.search(r'(?m)^ +compareAdaptive +true',cfg))
    masks=[15,23,31] if adaptive else MASKS
    flags = [setting(k) for k in ['estimateTerrain','robustTouchdown','followSupport','compareMotion']]
    if flags!=['true','false','false',str(pair and not adaptive).lower()] or 'ESKF primary terrain state=1' not in log:
        raise ValueError(file)
    if file.with_suffix('.subscribers').read_text().splitlines()!=['flat_trial']:
        raise ValueError('Unexpected ground truth subscriber')
    if route=='push':
        on,off=json.loads(file.with_suffix('.pulse').read_text())
        if not (5<=on<=5.05 and .149<=off-on<=.18):
            raise ValueError('Push timing')
    raw=coordinates(np.load(file),np.array([float(setting('initial'+k)) for k in 'XY']))
    mask=(raw[:,0]>=0)&(raw[:,0]<=seconds)
    ctrl='A' if pair else f'F{model}'
    sync='synchronous_simulation_mpc: true' in (folder/'share/cyberdog_description/config/gazebo.yaml').read_text()
    if sync!=('Test-only synchronous simulation MPC enabled' in log):
        raise ValueError('MPC mode mismatch')
    info=dict(run=folder.parent.name,route=route,seed=seed,ctrl=ctrl,sync=int(sync))
    expected=[(str(n),'1') for n in masks] if pair else ([(str(model),'0')] if model else [])
    if re.findall(r'ESKF motion mask=(\d+) shadow=(\d)',log)!=expected:
        raise ValueError('Model mismatch '+str(file))
    status='passive' if 'Switched from OCS2 State to passive' in log else (
        'low' if sustained_low(raw[mask]) is not None else 'ok')
    attempt=dict(**info,status=status,min_z=raw[mask,3].min())
    if status!='ok':
        return attempt, [], {}
    load(folder,route,seconds,mode=ctrl[0])
    poses={ctrl:raw[:,8:15]}
    diagnostics={}
    if pair:
        variants=np.load(file.with_suffix('.variants.npy'))
        extra=np.load(file.with_suffix('.motion.npy'))
        if extra.shape!=(len(raw),20*len(masks)) or not np.isfinite(extra).all():
            raise ValueError('Unpaired data')
        poses['KF']=variants[:,:7]
        poses['F0']=variants[:,71:78]  # 7 + 4 * 16, after B/C/D/E
        split=16*len(masks)
        for i,n in enumerate(masks):
            poses[f'F{n}']=extra[:,16*i:16*i+7]
            diagnostics[f'F{n}']=extra[mask,split+4*i:split+4*i+4]
    rows,curves=[],{}
    for name,pose in poses.items():
        data=np.column_stack([raw[:,:8],pose])
        values=evaluate(data,seconds)
        w=data[mask]
        curves[name]=w
        r=dict(**info,model=name,**{k:values[k] for k in FIELDS},
               z_rmse=np.sqrt(np.mean((w[:,10]-w[:,3])**2)))
        d=diagnostics.get(name)
        for j,k in enumerate(['tilt_sin','common_speed','shock','usage']):
            r[k]='' if d is None else d[:,j].mean()
        r['common_peak']='' if d is None else d[:,1].max()
        rows.append(r)
    return attempt,rows,curves


def plot(out,curves,label,choice):
    import matplotlib.pyplot as plt
    fig, axes=plt.subplots(3,1,figsize=(10,7),layout='constrained')
    xy,pos,z=axes
    w=curves['F0']
    xy.plot(w[:,1],w[:,2],color='black',lw=2.8,label='Gazebo')
    for name,c,ls in [('KF','#619048',':'),('A','#59667e','-.'),('F0','#2276b5','--'),(choice,'#d5501b','-')]:
        w=curves[name]
        kw=dict(color=c,label=name,ls=ls,lw=1.3)
        err=(w[:,8:11]-w[:,1:4])*1000
        xy.plot(w[:,8],w[:,9],**kw)
        pos.plot(w[:,0],np.linalg.norm(err,axis=1),**kw)
        z.plot(w[:,0],err[:,2],**kw)
    xy.set(xlabel='X (m)',ylabel='Y (m)')
    pos.set(ylabel='3D error (mm)')
    z.set(xlabel='Time (s)',ylabel='Z error (mm)')
    for ax in axes:
        ax.grid(alpha=.2)
        ax.margins(x=.01)
    xy.legend(ncol=5,fontsize=9)
    fig.suptitle(label+'    |    A = ESKF     F0 = ESKF + STA     '+choice+' = candidate')
    fig.savefig(out,dpi=140)
    plt.close(fig)


def plot_summary(out,summary):
    import matplotlib.pyplot as plt
    groups={'flat':'Flat','other':'Four disturbances','uneven':'Uneven','sync_uneven':'Uneven (sync)'}
    groups={g:v for g,v in groups.items() if any(r['group']==g for r in summary)}
    if not groups:
        return
    fig,axes=plt.subplots(len(groups),4,figsize=(12,2.4*len(groups)+.8),
                          squeeze=False,layout='constrained')
    colors=['#607185','#2367aa','#188473','#cf5b1a']
    for i,(g,title) in enumerate(groups.items()):
        entries=[r for r in summary if r['group']==g and r['model'] in ('F0','F15','F23','F31')]
        for j,k in enumerate(FIELDS):
            ax=axes[i,j]
            bars=ax.bar([r['model'] for r in entries],[r[k]*1000 for r in entries],color=colors)
            ax.bar_label(bars,fmt='%.3f',fontsize=8)
            ax.set_ylim(0,ax.get_ylim()[1]*1.17)
            ax.grid(axis='y',alpha=.18)
            if not j:
                ax.set_ylabel(title+' / n='+str(entries[0]['n']))
            if not i:
                ax.set_title(k.replace('_',' ')+(' (mm)' if j%2==0 else ' (mrad)'))
    fig.suptitle('Same-trajectory comparison   |   lower is better',fontsize=15)
    fig.savefig(out/'overview.png',dpi=145)
    plt.close(fig)


def main(root,out,choice):
    out.mkdir(exist_ok=True,parents=True)
    attempts,rows=[],[]
    for file in sorted(root.glob('*/*/*.npy')):
        if file.name.count('.')!=1 or file.parent.name not in ('F','compare'):
            continue
        attempt,values,curves=assess(file)
        attempts.append(attempt)
        rows.extend(values)
        if choice in curves and 'F0' in curves and 'A' in curves:
            plot(out/(attempt['run']+'_'+file.stem+'.png'),curves,
                 file.stem+' / seed '+str(attempt['seed']),choice)
    save(out/'attempts.csv',attempts)
    save(out/'metrics.csv',rows)
    summary=[]
    def group_of(r):
        if r['route']=='uneven':
            return 'sync_uneven' if r['sync'] else 'uneven'
        return 'flat' if r['route'] in DURATIONS else 'other'
    for group in ['flat','uneven','sync_uneven','other','closed']:
        if group=='closed':
            modes=sorted({r['ctrl'] for r in attempts if r['ctrl']!='A' and not r['sync']
                          and r['route']=='uneven'})
            if len(modes)<2:
                continue
            common=set.intersection(*[{r['seed'] for r in rows if r['ctrl']==m and not r['sync'] and r['route']=='uneven'}
                                      for m in modes])
            trials=[r for r in rows if r['ctrl'] in modes and not r['sync'] and r['seed'] in common and r['route']=='uneven']
        else:
            trials=[r for r in rows if r['ctrl']=='A' and group_of(r)==group]
        for name in ['KF','A','F0']+[f'F{n}' for n in MASKS+[31]]:
            runs=[r for r in trials if r['model']==name]
            if not runs:
                continue
            result=dict(group=group,model=name,n=len(runs),
                        **{k:np.mean([r[k] for r in runs]) for k in KEYS})
            summary.append(result)
            print(group,name,len(runs),*[round(1000*result[k],4) for k in KEYS])
    save(out/'summary.csv',summary)
    if choice and summary:
        plot_summary(out,summary)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('root',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--plot',choices=['F'+str(n) for n in MASKS+[31]])
    a=p.parse_args()
    main(a.root,a.out,a.plot)
