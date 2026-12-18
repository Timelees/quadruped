"""Audit full runs, including startup that is excluded from ATE/RPE."""
import csv
from pathlib import Path
import re
import sys

import numpy as np

from metrics import DURATIONS, MODES, summarize


def audit(root):
    summarize(root)
    with (root/'metrics.csv').open() as f:
        rows = list(csv.DictReader(f))
    if {(r['mode'], r['route']) for r in rows} != {(m,t) for m in MODES for t in DURATIONS}:
        raise ValueError('Expected all 15 runs')
    failures = []
    for r in rows:
        mode, route = r['mode'], r['route']
        folder = root/mode
        config = folder/'share/cyberdog_description/config'
        settings = (config/'ocs2/task.info').read_text()
        sta = re.search(r'^\s*useSTA\s+(\w+)',settings,re.M)
        if not sta or sta[1] != ('true' if mode=='sta' else 'false'):
            raise ValueError(f'{mode} STA configuration mismatch')
        log = (folder/(route+'.log')).read_text(errors='replace')
        estimator = 'Using Kalman Filter Estimator' if mode=='kf' else 'Using Error State Kalman Filter Estimator'
        if estimator not in log or 'Switch to gait: trot' not in log:
            raise ValueError(f'{mode}/{route} estimator or gait mismatch')
        graph = folder/(route+'.subscribers')
        if graph.exists():
            nodes = graph.read_text().splitlines()
            if 'flat_trial' not in nodes or 'ocs2_quadruped_controller' in nodes:
                raise ValueError(f'{mode}/{route} check Ground_Truth subscriptions')
        r['graph_checked'] = graph.exists()
        data = np.load(folder/(route+'.npy'))
        stand = data[(data[:,0]>=-5) & (data[:,0]<-3)]
        if len(stand)<2 or not np.isfinite(stand).all():
            raise ValueError('Missing standing phase')
        r['stand_max_z_error'] = np.abs(stand[:,3]-stand[:,10]).max()
        r['stand_min_z'] = stand[:,3].min()
        start = data[np.argmin(np.abs(data[:,0]))]
        r['initial_pos_error'] = np.linalg.norm(start[1:4]-start[8:11])
        if (r['status']!='ok' or float(r['seconds'])!=DURATIONS[route]
                or 'Switched from OCS2 State to passive' in log):
            failures.append((mode,route))
    with (root/'stability.csv').open('w',newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0],lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    if failures:
        raise SystemExit(f'Incomplete trials: {failures}')


if __name__ == '__main__':
    audit(Path(sys.argv[1]))
