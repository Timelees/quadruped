"""Independent closed loops: ROOT/model/seed/{eskf,F}/route.npy."""
import re
import sys
from pathlib import Path

import numpy as np
from height_eval import coordinates
from ablation import save
from metrics import evaluate, FIELDS, sustained_low


def read(file):
    folder = file.parent
    model = folder.parents[1].name
    seed = (folder/'seed.txt').read_text().strip()
    cfg = (folder/'share/cyberdog_description/config/ocs2/task.info').read_text()
    def setting(key):
        return re.search(r'(?m)^ +'+key+r' +(\S+)',cfg)[1]
    assert setting('estimateTerrain') == 'true'
    assert (setting('followSupport') == 'true') == (model in ('adaptive','follow'))
    assert (setting('robustTouchdown') == 'true') == (model in ('adaptive','impact'))
    assert folder.parent.name == seed
    mode = 'A' if folder.name=='eskf' else folder.name
    log = file.with_suffix('.log').read_text(errors='replace')
    if ('Switch to gait: trot' not in log or f'ESKF variant {mode} shadow=0' not in log
            or 'ESKF primary terrain state=1' not in log):
        raise ValueError(file)
    assert file.with_suffix('.subscribers').read_text().splitlines()==['flat_trial']
    seconds = float(file.with_suffix('.duration').read_text())
    data = coordinates(np.load(file),np.array([float(setting('initialX')),float(setting('initialY'))]))
    window = data[(data[:,0]>=0)&(data[:,0]<=seconds)]
    status = 'passive' if 'Switched from OCS2 State to passive' in log else (
        'low' if sustained_low(window) is not None else 'ok')
    failed = status != 'ok'
    row = dict(route=file.stem,seed=seed,mode=mode,model=model,status=status,
               min_z=window[:,3].min())
    values = evaluate(data,seconds) if not failed else {}
    row.update({k:values.get(k,'') for k in FIELDS})
    row['z_rmse'] = '' if failed else np.sqrt(np.mean((window[:,3]-window[:,10])**2))
    return row,window


def main(root,out):
    out.mkdir(exist_ok=True,parents=True)
    records = [read(p) for p in sorted(root.glob('*/*/*/*.npy')) if p.name.count('.')==1]
    save(out/'closed.csv',[r for r,_ in records])
    for r,_ in records:
        print(*list(r.values())[:5],*[round(r[k]*1000,3) for k in FIELDS+['z_rmse'] if r[k]!=''])
    return records


if __name__=='__main__':
    main(*map(Path,sys.argv[1:]))
