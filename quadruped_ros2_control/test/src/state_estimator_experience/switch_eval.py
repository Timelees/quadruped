"""Gazebo support transitions. Never condition accuracy on a short prefix."""
import re
import sys
from pathlib import Path
from collections import defaultdict

import numpy as np
from ablation import save
from height_eval import coordinates
from metrics import evaluate, FIELDS, sustained_low


def score(raw,pose,seconds):
    data=np.column_stack([raw[:,:8],pose])
    vals=evaluate(data,seconds)
    w=data[(data[:,0]>=0)&(data[:,0]<=seconds)]
    t=w[:,0]
    xy=w[:,8:10]-w[:,1:3]
    starts=t[t+.1<=t[-1]]
    ends=np.column_stack([np.interp(starts+.1,t,axis) for axis in xy.T])
    jump=np.linalg.norm(ends-xy[:len(starts)],axis=1)
    return dict(**{k:vals[k] for k in FIELDS},peak100=jump.max(),p99_100=np.percentile(jump,99),
                peak_t=starts[jump.argmax()],peak_tick=np.linalg.norm(np.diff(xy,axis=0),axis=1).max()),xy


def trial(path):
    folder=path.parent
    cfg=(folder/'share/cyberdog_description/config/ocs2/task.info').read_text()
    def value(key):
        return re.search(r'(?m)^ +'+key+r' +(\S+)',cfg)[1]
    log=path.with_suffix('.log').read_text(errors='replace')
    model=int(value('supportTransition'))
    paired=folder.name=='compare'
    sync='Test-only synchronous simulation MPC enabled' in log
    seconds=float(path.with_suffix('.duration').read_text())
    raw=coordinates(np.load(path),np.array([float(value('initial'+k)) for k in 'XY']))
    seed=int((folder/'seed.txt').read_text())
    window=(raw[:,0]>=0)&(raw[:,0]<=seconds)
    w=raw[window]
    info=dict(run=folder.parent.name,route=path.stem,seed=seed,primary=model,sync=int(sync),paired=int(paired))
    if 'ESKF variant F shadow=0' not in log:
        return dict(**info,status='wrong_config',min_z=w[:,3].min()),[],{}
    if (value('contactMotion')!='31' or value('estimateTerrain')!='true' or
            value('compareTransition')!=str(paired).lower() or 'Switch to gait: trot' not in log or
            path.with_suffix('.subscribers').read_text().splitlines()!=['flat_trial'] or
            'ESKF motion mask=31 shadow=0' not in log or
            ((paired or model) and f'Support transition mode={model} record={int(paired)}' not in log)):
        raise ValueError(path)
    status='passive' if 'Switched from OCS2 State to passive' in log else (
        'low' if sustained_low(w) is not None else 'ok')
    attempt=dict(**info,status=status,min_z=w[:,3].min())
    if status!='ok':
        return attempt,[],{}
    vals,xy=score(raw,raw[:,8:],seconds)
    curves={'time':w[:,0],'gt':w[:,1:3]}
    blank=dict(policy_p99='',flight_s='',unloaded_s='',edges='',peak_edge_dt='',correction_max='')
    rows=[dict(**info,source='primary',mode=model,**vals,**blank)]
    if paired:
        b=np.load(path.with_suffix('.switch.npy'))
        modes=[0,3,4,5] if 'Paired support transitions: 0 3 4 5' in log else [0,1,2]
        if b.shape!=(len(raw),19+19*len(modes)) or not np.isfinite(b).all():
            raise ValueError(path)
        q=b[window]
        curves.update(load=q[:,3:7],plan=q[:,2],lag=q[:,0]-q[:,1])
        for i,mode in enumerate(modes):
            j=19+19*i
            vals,xy=score(raw,b[:,j:j+7],seconds)
            flags=q[:,j+7].astype(int)
            feet=(flags[:,None] & np.array([8,4,2,1]))!=0
            # Duration with any classified support reporting under 3 N.
            dt=np.diff(w[:,0],append=seconds)
            edges=np.flatnonzero(np.diff(flags))+1
            dist=np.abs(w[edges,0]-(vals['peak_t']+.05))
            diag=dict(policy_p99=np.percentile(curves['lag'],99),
                      flight_s=dt[flags==0].sum(),unloaded_s=dt[np.any(feet&(curves['load']<3),axis=1)].sum(),
                      edges=len(edges),peak_edge_dt=dist.min() if len(dist) else '',
                      correction_max=q[:,j+10].max())
            rows.append(dict(**info,source='shadow',mode=mode,**vals,**diag))
            curves[mode]=xy
    return attempt,rows,curves


def graphics(out,items,choice):
    import matplotlib.pyplot as plt
    # Plot every valid pair. Use the largest baseline jump to select the zoom.
    for info,rows,c in items:
        if choice not in c or 0 not in c:
            continue
        mid=next(r['peak_t'] for r in rows if r['source']=='shadow' and r['mode']==0)+.05
        fig,ax=plt.subplots(4,1,figsize=(10,8.6),layout='constrained')
        t=c['time']
        ax[0].plot(*c['gt'].T,color='black',lw=2.3,label='Gazebo')
        for k,color in [(0,'#28689a'),(choice,'#d4541e')]:
            label='F31' if k==0 else f'T{k}'
            kw=dict(color=color,label=label,lw=1.3,ls='--' if k==0 else '-')
            ax[0].plot(*(c['gt']+c[k]).T,**kw)
            ax[1].plot(t,np.linalg.norm(c[k],axis=1)*1000,**kw)
            delta=c[k]-c[k][np.searchsorted(t,mid-.05)]
            ax[2].plot(t,np.linalg.norm(delta,axis=1)*1000,**kw)
        ax[0].set(xlabel='X (m)',ylabel='Y (m)')
        ax[0].legend(ncol=3)
        ax[1].set(ylabel='XY error (mm)',xlabel='Time (s)')
        ax[1].axvspan(mid-.05,mid+.05,color='gray',alpha=.24)
        ax[2].set(ylabel='XY error change (mm)')
        for i,foot in enumerate(['FL','FR','RL','RR']):
            ax[3].plot(t,c['load'][:,i],label=foot,lw=1.)
        ax[3].legend(ncol=4,fontsize=8)
        ax[3].set(ylabel='Foot force (N)',xlabel='Time (s)')
        edges=t[1:][np.diff(c['plan'])!=0]
        for a in ax[2:]:
            a.set_xlim(mid-.18,mid+.18)
            a.axvspan(mid-.05,mid+.05,color='gray',alpha=.15)
            for edge in edges[np.abs(edges-mid)<.18]:
                a.axvline(edge,color='#354154',ls=':',lw=1.4)
        for a in ax:
            a.grid(alpha=.2)
        fig.suptitle(f"{info['run']} / {info['route']}    |    Gray: peak 100 ms window    Dotted: planned switch")
        fig.savefig(out/(info['run']+'_'+info['route']+'.png'),dpi=135)
        plt.close(fig)


def main(root,out,choice=None):
    out.mkdir(parents=True,exist_ok=True)
    items=[trial(p) for p in sorted(root.glob('*/*/*.npy')) if p.name.count('.')==1]
    attempts=[i for i,_,_ in items]
    records=[r for _,rows,_ in items for r in rows]
    save(out/'attempts.csv',attempts)
    save(out/'metrics.csv',records)
    groups=defaultdict(list)
    for r in records:
        # Do not pool primary controls or independent runs with shadow estimates.
        key=tuple(r[k] for k in ('route','sync','paired','primary','source','mode'))
        groups[key].append(r)
    means=[]
    for key,rr in sorted(groups.items()):
        keys=FIELDS+['peak100','p99_100','peak_tick']
        if key[-2]=='shadow':
            keys+=['policy_p99','flight_s','unloaded_s','correction_max']
        means.append(dict(zip(('route','sync','paired','primary','source','mode'),key),
                          n=len(rr),**{k:np.mean([r[k] for r in rr]) if k in keys else ''
                                      for k in FIELDS+['peak100','p99_100','peak_tick','policy_p99',
                                                       'flight_s','unloaded_s','correction_max']}))
        print(*key,len(rr),*[round(means[-1][k]*1000,3) for k in keys])
    save(out/'summary.csv',means)
    pairs=[r for r in records if r['route']=='uneven' and r['source']=='shadow' and r['sync']]
    pooled=[]
    for mode in sorted({r['mode'] for r in pairs}):
        group=[r for r in pairs if r['mode']==mode]
        pooled.append(dict(mode=mode,n=len(group),
                           switch_windows=sum(r['peak_edge_dt']!='' and r['peak_edge_dt']<=.050001 for r in group),
                           **{k:np.mean([r[k] for r in group]) for k in FIELDS+[
                              'peak100','peak_tick','p99_100','unloaded_s','flight_s','policy_p99']}))
    save(out/'paired.csv',pooled)
    if choice is not None:
        graphics(out,items,choice)
        if pairs:
            import matplotlib.pyplot as plt
            fig,axes=plt.subplots(1,2,figsize=(11,4.6),layout='constrained')
            runs=sorted({r['run'] for r in pairs})
            for ax,field,title in zip(axes,['peak100','ATE_pos'],['Peak XY error change over 100 ms','Position ATE']):
                for k,offset,color in [(0,-.24,'#64758b'),(4,0,'#177c83'),(5,.24,'#d4541e')]:
                    rr={r['run']:r[field] for r in pairs if r['mode']==k}
                    if not rr:
                        continue
                    ax.barh(np.arange(len(runs))+offset,[rr[x]*1000 for x in runs],.23,
                            label='F31' if k==0 else f'T{k}',color=color)
                ax.set_yticks(np.arange(len(runs)),[x.replace('sync','T').replace('_',' / ') for x in runs])
                ax.invert_yaxis()
                ax.set(xlabel='mm',title=title)
                ax.grid(axis='x',alpha=.2)
            axes[0].legend(fontsize=8)
            fig.suptitle('Uneven terrain   |   controlling mode / seed   |   same-trajectory shadows')
            fig.savefig(out/'overview.png',dpi=145)
            plt.close(fig)


if __name__=='__main__':
    main(Path(sys.argv[1]),Path(sys.argv[2]),int(sys.argv[3]) if len(sys.argv)>3 else None)
