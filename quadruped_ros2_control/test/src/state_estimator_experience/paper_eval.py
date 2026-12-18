"""Replay synchronized Gazebo trials. Input directory layout: ROUTE/compare/ROUTE.*"""
from pathlib import Path
import os
import re
import subprocess
import sys

import numpy as np
from ablation import save
from height_eval import coordinates
from metrics import evaluate, sustained_low, FIELDS
from stress import CASES

MODEL = ['ESKF','InEKF','IterEKF','UKF','ESKF-MEAN','OPESKF']
ONLINE = ['KF','A','B','C','D','E','F','G','F31']
FLAT = ['straight','left','right','circle','curve']


def replay(folder, route, exe):
    base = folder/route
    duration = float(base.with_suffix('.duration').read_text())
    data = np.load(base.with_suffix('.npy'))
    packet = np.load(base.with_suffix('.paper.npy'))
    cfg = (folder/'share/cyberdog_description/config/ocs2/task.info').read_text()
    def setting(name):
        return float(re.search(rf'(?m)^ +{name} +([^ ]+)',cfg)[1])
    local = coordinates(data, np.array([setting('initialX'),setting('initialY')]))
    log = base.with_suffix('.log').read_text(errors='replace')
    if ('Switched from OCS2 State to passive' in log or sustained_low(data[data[:,0]>=0]) is not None
            or 'Switch to gait: trot' not in log or 'ESKF motion mask=31 shadow=1' not in log
            or 'ESKF variant A shadow=0' not in log or setting('contactProcessNoise') != .48
            or base.with_suffix('.subscribers').read_text().splitlines()!=['flat_trial']):
        raise ValueError(f'Invalid trial {base}')
    dt = np.diff(data[:,0])
    if (packet.shape!=(len(data),105) or not np.isfinite(packet).all()
            or not np.allclose(dt,.005) or not np.all(packet[data[:,0]>=0,100])):
        raise ValueError(f'Invalid sensor packet {base}')
    # Send only raw sensor/model data, never truth or online estimates.
    sensor = np.column_stack([np.r_[0.,dt],packet[:,56:],np.full(len(data),setting('FootRadius'))])
    out = subprocess.run([exe,'replay'],input=sensor.tobytes(),stdout=subprocess.PIPE,
                         env=dict(os.environ,OMP_NUM_THREADS='1'),check=True)
    offline = np.frombuffer(out.stdout,dtype=float).reshape(len(data),len(MODEL),7).copy()
    offline[:,:,:2] += [setting('initialX'),setting('initialY')]
    poses = dict(zip(MODEL,offline.transpose(1,0,2)))
    poses.update(zip(ONLINE,[packet[:,:7],data[:,8:],*packet[:,7:56].reshape(-1,7,7).transpose(1,0,2)]))
    return local,duration,poses


def analyze(root,dest,exe):
    dest.mkdir(parents=True,exist_ok=True)
    rows = []
    for route in [*FLAT,'slippery',*CASES]:
        local,duration,poses = replay(root/route/'compare',route,exe)
        for name,pose in poses.items():
            stats = evaluate(np.column_stack([local[:,:8],pose]),duration)
            rows.append(dict(route=route,method=name,**stats))
        keep = (local[:,0]>=0)&(local[:,0]<=duration)
        np.savez_compressed(dest/(route+'.npz'),t=local[keep,0],truth=local[keep,1:8],
                            **{name:x[keep] for name,x in poses.items()})
        print(route,stats['length'],flush=True)
    save(dest/'metrics.csv',rows)
    summary = []
    for group,routes in [('flat',FLAT),('slippery',['slippery']),('stress',CASES),('all',FLAT+['slippery',*CASES])]:
        for name in poses:
            subset = [r for r in rows if r['route'] in routes and r['method']==name]
            summary.append(dict(group=group,method=name,
                                **{k:np.mean([r[k] for r in subset]) for k in FIELDS}))
    save(dest/'summary.csv',summary)


if __name__=='__main__':
    analyze(*map(Path,sys.argv[1:]))
