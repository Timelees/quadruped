"""Recompute all paired scores and timing statistics from the public CSVs."""
import csv
import sys
from pathlib import Path
import numpy as np
from metrics import evaluate, FIELDS, sustained_low
from whole_robot import METHODS, ROUTES, FLAT
from whole_export import HEADER, DURATION


def verify(root):
    def read(path,header):
        with (root/path).open() as f:
            stream=csv.reader(f)
            assert next(stream)==header
            routes,values=zip(*((r[0],r[1:]) for r in stream))
        a=np.asarray(values,float)
        assert np.isfinite(a).all() and len(a)==len(grid)
        assert routes==labels
        np.testing.assert_allclose(a[:,0],grid,atol=1e-10,rtol=0)
        return a[:,1:]

    def table(filename,*names):
        with (root/'results'/filename).open() as f:
            rows=list(csv.DictReader(f))
        d={tuple(row[k] for k in names):row for row in rows}
        assert len(d)==len(rows)
        return d

    def check(row,values,keys=FIELDS):
        np.testing.assert_allclose([float(row[k]) for k in keys],values,atol=1e-12,rtol=1e-12)

    labels=tuple(r for r in ROUTES for _ in range(200*DURATION[r]+1))
    grid=np.concatenate([np.arange(200*DURATION[r]+1)/200 for r in ROUTES])
    xy=read('trajectory.csv',['route','time_s']+[f'{n}_{axis}_m' for n in ['gt',*METHODS] for axis in 'xyz'])
    dt=read('RunTime.csv',['route','time_s']+[n+'_us' for n in METHODS])
    assert (dt>0).all()
    metrics=table('metrics.csv','method','route')
    summary=table('summary.csv','method','group')
    byroute=table('runtime_by_route.csv','method','route')
    cost=table('runtime_summary.csv','method')
    assert len(metrics)==len(byroute)==len(ROUTES)*len(METHODS)
    stable=[r for r in ROUTES if metrics['KF',r]['status']=='ok']
    labels_array=np.array(labels)
    def check_time(row,t):
        assert int(row['frames'])==len(t)
        check(row,[np.mean(t),*np.percentile(t,[50,95,99]),max(t)],
              ['mean_us','median_us','p95_us','p99_us','max_us'])
    for i,n in enumerate(METHODS):
        pose=read(n+'.csv',HEADER)
        if i==0:
            ref=pose[:,:7]
            np.testing.assert_array_equal(ref[:,:3],xy[:,:3])
        np.testing.assert_array_equal(pose[:,:7],ref)
        np.testing.assert_array_equal(pose[:,7:10],xy[:,3+3*i:6+3*i])
        check_time(cost[n,],dt[:,i])
        scores={}
        for r in ROUTES:
            mask=labels_array==r
            x=np.column_stack([grid[mask],pose[mask]])
            assert (r in stable)==(sustained_low(x) is None)
            v=evaluate(x,DURATION[r])
            scores[r]=[v[k] for k in FIELDS]
            check(metrics[n,r],scores[r])
            assert int(metrics[n,r]['frames'])==len(x)
            check_time(byroute[n,r],dt[mask,i])
        for group,rs in [('all',ROUTES),('stable',stable),('flat',FLAT),('stress',ROUTES[len(FLAT):])]:
            check(summary[n,group],np.mean([scores[r] for r in rs],axis=0))
    print('PASS',len(grid),'shared frames,',dt.size,'updates,',len(metrics),'trials,',len(summary),'means')


if __name__=='__main__':
    verify(Path(sys.argv[1]))
