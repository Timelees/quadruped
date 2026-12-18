"""Select the first complete run per mode, keeping all failures in attempts.csv."""
import csv
from pathlib import Path
import sys

import numpy as np

from metrics import DURATIONS, FIELDS, MODES, evaluate, summarize, sustained_low


def write_csv(file, rows):
    with file.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys(),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def compare(out, roots):
    out.mkdir(parents=True,exist_ok=True)
    attempts = []
    for root in roots:
        summarize(root)
        with (root/'metrics.csv').open() as f:
            attempts.extend(dict(batch=root.name,**r) for r in csv.DictReader(f))
    write_csv(out/'attempts.csv', attempts)
    selected = []
    for route in DURATIONS:
        durations = sorted({float(a['seconds']) for a in attempts if a['route']==route})
        for duration in durations:
            group = [a for a in attempts if a['route']==route and float(a['seconds'])==duration]
            complete = [a for a in group if a['status']=='ok']
            if {r['mode'] for r in complete} != set(MODES):
                print('Incomplete',route,duration)
                continue
            for mode in MODES:
                selected.append(next(a for a in complete if a['mode']==mode))
    if selected:
        write_csv(out/'complete.csv',selected)
    # Separate fixed-length comparisons. Keep first qualifying prefix even
    # when the vehicle fell later. Never join disconnected segments.
    prefixes = windows(attempts, roots, dict.fromkeys(DURATIONS,10))
    if prefixes:
        write_csv(out/'first10.csv',prefixes)
    matched = windows(attempts, roots, dict(straight=10,left=35,right=30,circle=42,curve=25))
    if matched:
        write_csv(out/'matched.csv',matched)
    for tag,rows in [('complete',selected),('first10',prefixes)]:
        if not rows or len(rows)%3 or len({r['route'] for r in rows})*3!=len(rows):
            continue
        for mode in MODES:
            values = [[float(r[k]) for k in FIELDS] for r in rows if r['mode']==mode]
            print(tag,mode,len(values),np.mean(values,axis=0))


def windows(attempts, roots, limits):
    prefixes = []
    for route in DURATIONS:
        seconds = limits[route]
        for mode in MODES:
            for a in attempts:
                if (a['mode'],a['route'],float(a['seconds'])) != (mode,route,DURATIONS[route]):
                    continue
                root = next(r for r in roots if r.name==a['batch'])
                data = np.load(root/mode/(route+'.npy'))
                trial = data[(data[:,0]>=0) & (data[:,0]<=seconds)]
                if seconds == DURATIONS[route] and a["status"] != "ok":
                    continue
                if sustained_low(trial) is not None:
                    continue
                try:
                    result = evaluate(data,seconds)
                except ValueError:
                    continue
                prefixes.append(dict(batch=root.name,route=route,mode=mode,seconds=seconds,**result))
                break
    return prefixes


if __name__=='__main__':
    compare(Path(sys.argv[1]), [Path(x) for x in sys.argv[2:]])
