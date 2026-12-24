"""Offline centerline check for stair10cm only. Never feeds control."""
import json
import sys
from pathlib import Path
import numpy as np


def score(path):
    profiles = np.load(path/'profiles.npy')
    truth = np.loadtxt(path/'Ground_Truth.csv',delimiter=',')
    # Same startup XY origin as the estimator benchmark.
    origin = truth[0,2]
    x = profiles[:,1] + origin
    z = profiles[:,4:]
    grid = x[:,None] + (np.arange(z.shape[1])+.5-z.shape[1]/2)*profiles[:,3,None]
    rows = []
    for i in range(7):
        center = 2.4 + i*.3
        # Compare the tread center with the preceding tread, before arrival.
        ahead = (center-x >= .85) & (center-x <= 1.2)
        values = []
        for cells, heights in zip(grid[ahead], z[ahead]):
            patches = [heights[np.abs(cells-c)<.06] for c in (center-.3,center)]
            if all(np.isfinite(a).sum() >= 3 for a in patches):
                values.append(np.nanmedian(patches[1])-np.nanmedian(patches[0]))
        mm = 1000*np.asarray(values)
        rows.append([i+1,int(ahead.sum()),len(mm),int((np.abs(mm-100)<=20).sum()),
                     *([round(float(v),2) for v in np.percentile(mm,[5,50,95])] if len(mm) else [None]*3)])
    last = truth[-1]
    result = dict(frames=len(x), max_gap_s=round(float(np.max(np.diff(profiles[:,0]))*1e-9),3),
                  end_xyz=last[2:5].round(3).tolist(), end_up_cos=float(1-2*(last[5]**2+last[6]**2)),
                  columns=['step','frames','valid','within_20mm','p05_mm','median_mm','p95_mm'],steps=rows)
    print(path,result)
    (path/'map_score.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__ == '__main__':
    for directory in sys.argv[1:]:
        score(Path(directory))
