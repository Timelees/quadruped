"""Compare paired experiments by method, with a fixed set of shared stable routes."""
import csv
import sys
from pathlib import Path
import numpy as np
from metrics import FIELDS
from ablation import save
from whole_robot import METHODS, ROUTES


def compare(before,after):
    def rows(folder,name):
        with (folder/'results'/name).open() as f:
            return list(csv.DictReader(f))
    scores=[{(v['method'],v['route']):v for v in rows(folder,'metrics.csv')} for folder in (before,after)]
    times=[{v['method']:v for v in rows(folder,'runtime_summary.csv')} for folder in (before,after)]
    stable=[r for r in ROUTES if all(data[n,r]['status']=='ok' for data in scores for n in METHODS)]
    print('Shared stable routes',stable)
    result=[]
    for name in METHODS:
        for group,rs in [('all',ROUTES),('common_stable',stable)]:
            row=dict(method=name,group=group,scenes=len(rs))
            for k in FIELDS:
                a,b=[1000*np.mean([float(data[name,r][k]) for r in rs]) for data in scores]
                unit='mm' if k.endswith('pos') else 'mrad'
                row[k+'_'+unit+'_before']=a
                row[k+'_'+unit+'_after']=b
            result.append(row)
    save(after/'results/accuracy_changes.csv',result)
    result=[]
    for name in METHODS:
        row=dict(method=name)
        for k in ('mean_us','median_us','p95_us','p99_us','max_us'):
            a,b=[float(data[name][k]) for data in times]
            row[k+'_before']=a
            row[k+'_after']=b
            row[k+'_reduction_pct']=100*(1-b/a)
        result.append(row)
    save(after/'results/runtime_changes.csv',result)


if __name__=='__main__':
    compare(*map(Path,sys.argv[1:]))
