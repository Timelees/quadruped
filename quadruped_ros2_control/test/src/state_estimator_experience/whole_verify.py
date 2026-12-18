"""Recompute scores from the delivered pose files and check the trajectory join."""
import csv
import sys
from pathlib import Path
import numpy as np
from metrics import evaluate, FIELDS, sustained_low
from whole_robot import METHODS, ROUTES, FLAT


def verify(folder):
    def records(filename):
        with (folder/'results'/filename).open() as stream:
            return list(csv.DictReader(stream))

    def check(row, values):
        np.testing.assert_allclose([float(row[k]) for k in FIELDS],values,rtol=0,atol=1e-12)

    stats={(x['method'],x['route']):x for x in records('metrics.csv')}
    with (folder/'trajectory.csv').open() as stream:
        reader=csv.reader(stream)
        assert next(reader)==['route','time_s']+[f'{n}_{kind}_{axis}_m' for n in METHODS
                                                 for kind in ('gt','est') for axis in 'xyz']
        routes, data=zip(*((x[0],x[1:]) for x in reader))
    tracks=np.asarray(data,float)
    del data
    scores={}
    for i,name in enumerate(METHODS):
        with (folder/(name+'.csv')).open() as stream:
            reader=csv.reader(stream)
            next(reader)
            labels,poses=zip(*((x[0],x[1:]) for x in reader))
        assert labels==routes
        poses=np.asarray(poses,float)
        assert np.isfinite(poses).all()
        np.testing.assert_allclose(poses[:,0],tracks[:,0],atol=1e-10,rtol=0)
        np.testing.assert_array_equal(poses[:,[1,2,3,8,9,10]],tracks[:,1+i*6:7+i*6])
        for r in ROUTES:
            x=poses[np.asarray(labels)==r]
            row=stats[name,r]
            assert len(x)==int(row['frames'])
            np.testing.assert_allclose(x[:,0],np.arange(len(x))/200,atol=1e-10,rtol=0)
            if row['status']!='ok':
                assert not any(row[k] for k in FIELDS)
                if row['status']=='low_base':
                    assert sustained_low(x) is not None
                continue
            assert sustained_low(x) is None
            v=evaluate(x,x[-1,0])
            scores[name,r]=[v[k] for k in FIELDS]
            check(row,scores[name,r])
    groups={'all':ROUTES,'flat':FLAT,'stress':ROUTES[len(FLAT):]}
    summary=records('summary.csv')
    assert len(summary)==len(groups)*len(METHODS)
    for row in summary:
        name=row['method']
        courses=groups[row['group']]
        common=[r for r in courses if all((n,r) in scores for n in METHODS)]
        assert len(common)==int(row['common'])
        assert sum((name,r) in scores for r in courses)==int(row['completed'])
        check(row,np.mean([scores[name,r] for r in common],axis=0))
    print('PASS:',len(tracks)*len(METHODS),'poses,',len(scores),'valid trials,',len(summary),'summaries')


if __name__=='__main__':
    verify(Path(sys.argv[1]))
