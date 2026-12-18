"""Export closed-loop evaluation poses in the shared initial XY frame."""
import csv
import re
import sys
from pathlib import Path

import numpy as np
from whole_robot import METHODS, ROUTES, FLAT, mode
from metrics import evaluate, sustained_low, FIELDS
from height_eval import coordinates
from ablation import save

POSE = ['x_m','y_m','z_m','qx','qy','qz','qw']
HEADER = ['route','time_s']+[f'{who}_{col}' for who in ['gt','est'] for col in POSE]
DURATION = dict(zip(ROUTES,[35,35,30,42,90,40,16,16,16,16,16]))


def trial(root,name,route):
    directory=root/name/route/mode(name)
    path=directory/route
    log=path.with_suffix('.log').read_text(errors='replace')
    cfg=directory/'share/cyberdog_description/config'
    task=(cfg/'ocs2/task.info').read_text()
    yaml=(cfg/'gazebo.yaml').read_text()
    def setting(key):
        return re.search(rf'(?m)^ +{key} +(\S+)',task)[1]
    msg='Using Kalman Filter Estimator' if name=='KF' else f'Using {METHODS[name]} estimator'
    if (msg not in log or 'synchronous_simulation_mpc: true' not in yaml
            or setting('useSTA')!=str('+' in name).lower() or setting('compareEstimators')!='false'
            or float(setting('contactProcessNoise'))!=.48 or setting('supportTransition')!='0'
            or path.with_suffix('.subscribers').read_text().splitlines()!=['flat_trial']
            or int((directory/'seed.txt').read_text())!=42
            or int(path.with_suffix('.duration').read_text())!=DURATION[route]):
        raise ValueError(f'Configuration mismatch {directory}')
    x=coordinates(np.load(path.with_suffix('.npy')),np.array([float(setting(k)) for k in ['initialX','initialY']]))
    x=x[(x[:,0]>=0)&(x[:,0]<=DURATION[route])]
    if not np.isfinite(x).all() or not np.allclose(np.diff(x[:,0]),.005):
        raise ValueError(f'Incomplete {directory}')
    if 'Switched from OCS2 State to passive' in log or sustained_low(x) is not None:
        status='safety_stop' if 'Switched from OCS2 State to passive' in log else 'low_base'
    elif 'Switch to gait: trot' not in log:
        status='no_trot'
    else:
        status='ok'
    return x,status


def export(root,out):
    results=out/'results'
    results.mkdir(exist_ok=True,parents=True)
    stats=[]
    paths={}
    for name in METHODS:
        with (out/(name+'.csv')).open('w',newline='') as stream:
            writer=csv.writer(stream,lineterminator='\n')
            writer.writerow(HEADER)
            for route in ROUTES:
                x,status=trial(root,name,route)
                writer.writerows([route,*row] for row in x)
                paths[name,route]=x[:,[0,1,2,3,8,9,10]]
                stats.append(dict(method=name,route=route,status=status,frames=len(x),
                                  **({k:v for k,v in evaluate(x,DURATION[route]).items() if k in FIELDS}
                                     if status=='ok' else dict.fromkeys(FIELDS))))
    save(results/'metrics.csv',stats)
    with (out/'trajectory.csv').open('w',newline='') as stream:
        writer=csv.writer(stream,lineterminator='\n')
        writer.writerow(['route','time_s']+[f'{name}_{kind}_{axis}_m' for name in METHODS
                                             for kind in ('gt','est') for axis in 'xyz'])
        for route in ROUTES:
            # Full outer join on the 200 Hz command-time grid. Never interpolate trajectories.
            grid=np.arange(DURATION[route]*200+1)
            a=np.full((len(grid),len(METHODS)*6),np.nan)
            for j,name in enumerate(METHODS):
                x=paths[name,route]
                k=np.rint(x[:,0]*200).astype(int)
                if not np.allclose(k/200,x[:,0],atol=1e-9): raise ValueError('Off grid')
                a[k,6*j:6*j+6]=x[:,1:]
            for i,row in enumerate(a):
                writer.writerow([route,i/200,*('' if np.isnan(v) else v for v in row)])
    common=[r for r in ROUTES if all(x['status']=='ok' for x in stats if x['route']==r)]
    summary=[]
    for group,courses in [('all',ROUTES),('flat',FLAT),('stress',ROUTES[5:])]:
        for name in METHODS:
            rows=[x for x in stats if x['method']==name and x['route'] in courses]
            shared=[x for x in rows if x['route'] in common]
            summary.append(dict(group=group,method=name,completed=sum(x['status']=='ok' for x in rows),
                                common=len(shared),**{k:np.mean([x[k] for x in shared]) for k in FIELDS}))
    save(results/'summary.csv',summary)
    print('Shared routes:',common)


if __name__=='__main__':
    export(*map(Path,sys.argv[1:]))
