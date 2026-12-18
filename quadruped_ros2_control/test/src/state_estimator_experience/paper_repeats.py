"""Separate stability audit for the archived pilot and uneven-ground repeats."""
from pathlib import Path
import sys

import numpy as np
from ablation import save
from metrics import evaluate, sustained_low
from paper_eval import replay


def audit(root, dest, exe):
    status, rows = [], []
    for name in ['failed/straight','uneven','smoke/uneven','repeat43/uneven','repeat44/uneven']:
        folder = root/name/'compare'
        route = Path(name).name
        raw = np.load(folder/(route+'.npy'))
        t = sustained_low(raw[raw[:,0]>=0])
        stopped = 'Switched from OCS2 State to passive' in (folder/(route+'.log')).read_text(errors='replace')
        status.append(dict(run=name,seed=(folder/'seed.txt').read_text(),low_time=t,stop=stopped))
        if t is not None or stopped:
            continue
        data,duration,poses = replay(folder,route,exe)
        for method,pose in poses.items():
            rows.append(dict(run=name,method=method,**evaluate(np.column_stack([data[:,:8],pose]),duration)))
    save(dest/'attempts.csv',status)
    save(dest/'uneven_repeats.csv',rows)


if __name__=='__main__':
    audit(*map(Path,sys.argv[1:]))
