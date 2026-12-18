"""Paired fixed floor / latched height / joint-state terrain comparison."""
import sys
from pathlib import Path
import numpy as np
from height_eval import analyze, FIELDS, DURATIONS, evaluate, save

MODELS = ('fixed','latched','joint')
KEYS = FIELDS+['z_rmse','raw_ATE_pos']


def trial(folder,route):
    duration = DURATIONS.get(route,16)
    seed = (folder/'seed.txt').read_text().strip()
    log = (folder/f'{route}.log').read_text(errors='replace')
    if 'ESKF primary terrain state=1' not in log or not all(
            f'ESKF paired {m} localHeight={v}' in log for m in 'AF' for v in (0,1)):
        raise ValueError('Missing terrain comparison')
    _,origin,(data,heights,pairs) = analyze(folder,route,duration)
    raw = np.load(folder/f'{route}.npy')
    legacy = np.load(folder/f'{route}.legacy.npy')
    if legacy.shape != (len(raw),32) or not np.isfinite(legacy).all():
        raise ValueError('Invalid legacy samples')
    mask=(raw[:,0]>=0)&(raw[:,0]<=duration)
    rows,errors=[],{}
    for mode,j in [('A',0),('F',16)]:
        fixed,joint=pairs[mode]
        errors[mode]=[]
        for model,pose in zip(MODELS,[fixed,legacy[mask,j:j+7],joint]):
            r=evaluate(np.column_stack((data[:,:8],pose)),duration)
            diff=pose[:,:3]-data[:,1:4]
            errors[mode].append(diff)
            rows.append(dict(route=route,seed=seed,mode=mode,model=model,
                             **{k:r[k] for k in FIELDS},z_rmse=np.sqrt(np.mean(diff[:,2]**2)),
                             raw_ATE_pos=np.sqrt(np.mean(np.sum((pose[:,:3]-raw[mask,1:4])**2,axis=1)))))
    return rows,(data[:,0],heights,errors)


def plot(samples,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':10,
                         'axes.spines.top':False,'axes.spines.right':False,'text.color':'#183347'})
    fig,axes=plt.subplots(len(samples),2,figsize=(12,2+2*len(samples)),sharex=True,squeeze=False)
    fig.subplots_adjust(top=.83,left=.08,right=.98,hspace=.36,wspace=.19)
    fig.suptitle('起伏地面  /  三种足高模型相对 Gazebo 真值的误差',fontsize=18)
    for row,(seed,(t,h,errors)) in enumerate(samples.items()):
        for ax,col in zip(axes[row],(2,None)):
            for d,name,color in zip(errors['F'],('固定地面','落足锁定','联合估计'),('#8791aa','#cb7820','#00756b')):
                ax.plot(t,1000*(d[:,col] if col is not None else np.linalg.norm(d,axis=1)),
                        label=name,color=color,lw=1.25)
            ax.grid(color='#e2ebef')
            ax.set_xlim(0,16)
            ax.set_title(f'F · 种子 {seed}    '+('Z 偏差 (mm)' if col is not None else '三维位置偏差 (mm)'),loc='left')
    for ax in axes[-1]:
        ax.set_xlabel('时间 (s)')
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.94),ncol=3,frameon=False)
    fig.savefig(out/'uneven.png',dpi=150)
    plt.close(fig)


def main(root,out):
    out.mkdir(exist_ok=True,parents=True)
    rows,samples,means=[],{},[]
    attempts=[]
    for run in sorted(root.glob('repeat*')):
        folder=run/'compare'
        seed=int((folder/'seed.txt').read_text())
        try:
            batch,sample=trial(folder,'uneven')
        except ValueError as exc:
            if 'Unstable run' not in str(exc):
                raise
            status='unstable'
        else:
            status='duplicate' if seed in samples else 'ok'
            if status=='ok':
                rows.extend(batch)
                samples[seed]=sample
        attempts.append(dict(run=run.name,seed=seed,status=status))
    save(out/'attempts.csv',attempts)
    if not samples:
        raise ValueError('No complete uneven trial')
    plot(samples,out)
    for route in DURATIONS:
        rows.extend(trial(root/'compare',route)[0])
    for group in ('flat','uneven'):
        for mode in 'AF':
            for model in MODELS:
                subset=[r for r in rows if (r['route']=='uneven')==(group=='uneven')
                        and r['mode']==mode and r['model']==model]
                means.append(dict(group=group,mode=mode,model=model,
                                  **{k:np.mean([r[k] for r in subset]) for k in KEYS}))
    save(out/'paired.csv',rows)
    save(out/'means.csv',means)


if __name__=='__main__':
    main(*map(Path,sys.argv[1:]))
