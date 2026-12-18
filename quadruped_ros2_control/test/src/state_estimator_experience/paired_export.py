"""Export synchronized pose and steady-clock measurements from paired_run."""
import csv
from contextlib import ExitStack
from pathlib import Path
import sys
import numpy as np
from ablation import save
from metrics import evaluate, FIELDS, sustained_low
from unified_eval import read_trial, NAMES
from whole_robot import METHODS, ROUTES, FLAT
from whole_export import HEADER, DURATION

WIRE = ['KF']+[n+suffix for n in NAMES for suffix in ('','+STA')]
KEYS = [n.replace('ESKF-MEAN','MEAN') for n in METHODS]


def writer(stack,path,header):
    f=stack.enter_context(path.open('w',newline=''))
    out=csv.writer(f,lineterminator='\n')
    out.writerow(header)
    return out


def timing(samples):
    return [dict(method=n,frames=len(v),mean_us=v.mean(),median_us=np.median(v),
                 p95_us=np.percentile(v,95),p99_us=np.percentile(v,99),max_us=v.max())
            for n,v in zip(METHODS,samples.T)]


def export(root,out):
    results=out/'results'
    results.mkdir(parents=True,exist_ok=True)
    scores=[]
    costs=[]
    with ExitStack() as stack:
        files=[writer(stack,out/(n+'.csv'),HEADER) for n in METHODS]
        paths=writer(stack,out/'trajectory.csv',['route','time_s']+
                     [f'{n}_{axis}_m' for n in ['gt',*METHODS] for axis in 'xyz'])
        timer=writer(stack,out/'RunTime.csv',['route','time_s']+[n+'_us' for n in METHODS])
        for r in ROUTES:
            folder=root/r/'compare'
            raw,duration,poses=read_trial(folder,r,allow_low_base=True)
            times=np.load(folder/(r+'.runtime.npy'))
            if times.shape!=(len(raw),len(WIRE)) or not np.isfinite(times).all() or np.any(times<=0):
                raise ValueError('Invalid timing '+r)
            keep=(raw[:,0]>=0)&(raw[:,0]<=duration)
            ref=raw[keep,:8]
            np.testing.assert_allclose(ref[:,0],np.arange(200*DURATION[r]+1)/200,atol=1e-10)
            status="low_base" if sustained_low(ref) is not None else "ok"
            dt=times[keep][:,[WIRE.index(k) for k in KEYS]]
            costs.append(dt)
            timer.writerows([r,t,*v] for t,v in zip(ref[:,0],dt))
            tracks=[ref[:,:4]]
            for f,n,k in zip(files,METHODS,KEYS):
                pose=poses[k][keep]
                tracks.append(pose[:,:3])
                x=np.column_stack([ref,pose])
                f.writerows([r,*v] for v in x)
                metrics=evaluate(x,duration)
                scores.append(dict(method=n,route=r,status=status,frames=len(ref),**{k:metrics[k] for k in FIELDS}))
            paths.writerows([r,*v] for v in np.column_stack(tracks))
    save(results/'metrics.csv',scores)
    save(results/'runtime_summary.csv',timing(np.vstack(costs)))
    save(results/'runtime_by_route.csv',[dict(route=r,**v) for r,x in zip(ROUTES,costs) for v in timing(x)])
    stable=[r for r in ROUTES if all(v['status']=='ok' for v in scores if v['route']==r)]
    summary=[]
    for group,rs in [('all',ROUTES),('stable',stable),('flat',FLAT),('stress',ROUTES[len(FLAT):])]:
        for n in METHODS:
            rows=[v for v in scores if v['method']==n and v['route'] in rs]
            summary.append(dict(group=group,method=n,scenes=len(rows),
                                **{k:np.mean([v[k] for v in rows]) for k in FIELDS}))
    save(results/'summary.csv',summary)


if __name__=='__main__':
    export(*map(Path,sys.argv[1:]))
