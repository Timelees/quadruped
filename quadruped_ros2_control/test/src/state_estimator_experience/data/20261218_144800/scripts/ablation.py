"""Matched Gazebo timestamps. Raw world-frame ATE, 1 m RPE and plot samples."""
import csv
import json
from pathlib import Path
import sys
import numpy as np
from metrics import DURATIONS, FIELDS, evaluate, sustained_low
from stress import CASES

NAMES = ['KF', *'ABCDEFG']


def load(folder, route, seconds, mode='A'):
    data = np.load(folder/(route+'.npy'))
    log = (folder/(route+'.log')).read_text(errors='replace')
    subscribers = (folder/(route+'.subscribers')).read_text().splitlines()
    if 'flat_trial' not in subscribers or 'ocs2_quadruped_controller' in subscribers:
        raise ValueError('Ground truth graph mismatch')
    if f'ESKF variant {mode} shadow=0' not in log or 'Switch to gait: trot' not in log:
        raise ValueError('Configuration mismatch')
    mask = (data[:,0]>=0)&(data[:,0]<=seconds)
    if sustained_low(data[mask]) is not None or 'Switched from OCS2 State to passive' in log:
        raise ValueError(f'Unstable run {folder} {route}')
    if mode!='A':
        return evaluate(data,seconds)
    aux = np.load(folder/(route+'.variants.npy'))
    if aux.shape!=(len(data),103) or not np.isfinite(aux).all():
        raise ValueError('Unpaired comparison data')
    if not all(f'ESKF variant {v} shadow=1' in log for v in 'BCDEFG'):
        raise ValueError('Missing shadow')
    views = aux[:,7:].reshape(-1,6,16)
    poses = [aux[:,:7],data[:,8:]]+[views[:,i,:7] for i in range(6)]
    result, diagnostic = [], []
    subset = np.flatnonzero(mask)
    sample = subset[np.linspace(0,len(subset)-1,min(1501,len(subset)),dtype=int)]
    graph = dict(t=data[sample,0].round(4).tolist(),gt=data[sample,1:4].round(6).tolist(),error={},metrics={})
    for j,(name, pose) in enumerate(zip(NAMES,poses)):
        values = evaluate(np.column_stack([data[:,:8],pose]),seconds)
        result.append(dict(route=route,mode=name,**{k:values[k] for k in FIELDS}))
        graph['metrics'][name] = [values[k] for k in FIELDS]
        graph['error'][name] = ((pose[sample,:3]-data[sample,1:4])*1000).round(5).tolist()
        if j>=2:
            v = views[mask,j-2,7:]
            diagnostic.append(dict(route=route,mode=name,samples=len(v),
                                   acceleration_mean_norm=np.linalg.norm(v[:,:3],axis=1).mean(),
                                   normalized_innovation=v[:,3].mean(), gain=v[:,4].mean(),
                                   slip_norm=v[:,5].mean(), consistency=v[:,6].mean(),
                                   wrench_norm=v[:,7].mean(), learning=v[:,8].mean()))
            for key, first in [("normalized_innovation","D"), ("gain","D"), ("learning","D"),
                               ("slip_norm","F"), ("consistency","G"), ("wrench_norm","G")]:
                if name < first:
                    diagnostic[-1][key] = ""
    return result, diagnostic, graph


def save(path,rows):
    if rows:
        with path.open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n')
            w.writeheader()
            w.writerows(rows)


def main(root,out):
    out.mkdir(exist_ok=True,parents=True)
    rows,diagnostics,plots,closed = [],[],{},[]
    for route,seconds in {**DURATIONS,**dict.fromkeys(CASES,16)}.items():
        folder=(root if route in DURATIONS else root/route)/'compare'
        if not (folder/(route+'.npy')).exists():
            print('Missing',route)
            continue
        values,d,plots[route]=load(folder,route,seconds)
        rows.extend(values)
        diagnostics.extend(d)
    for mode in 'CDEFG':
        if (root/mode/'straight.npy').exists():
            values=load(root/mode,'straight',40,mode)
            closed.append(dict(route='straight',mode=mode,**{k:values[k] for k in FIELDS}))
    save(out/'metrics.csv',rows)
    save(out/'diagnostics.csv',diagnostics)
    save(out/'closed.csv',closed)
    if set(DURATIONS)<=plots.keys():
        means=[]
        for name in NAMES:
            group=[r for r in rows if r['mode']==name and r['route'] in DURATIONS]
            means.append(dict(mode=name,**{k:np.mean([r[k] for r in group]) for k in FIELDS}))
            print(name,*('%.6f'%(means[-1][k]*1000) for k in FIELDS))
        save(out/'flat_mean.csv',means)
    template=Path(__file__).with_name('deviation.html').read_text()
    (out/'index.html').write_text(template.replace('/*DATA*/{}',json.dumps(plots,separators=(',',':'),allow_nan=False)))


if __name__=='__main__':
    main(*map(Path,sys.argv[1:]))
