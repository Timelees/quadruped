#!/usr/bin/env python3
"""Audit the ENTIRE remaining curve using adaptive Bernstein enclosures.

This is independent verification, not a replacement planner. Positive sampled
clearances never count as proof. A leaf passes only if its enclosing AABB is
separated from the sphere-inflated solid obstacle and its tip stays above ground.
Unresolved leaves count as failures. All rejected planner trials stay in n.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import numpy as np


def spline_segments(spline,evaluate,start,end):
    """Recover exact degree-five Bernstein pieces, with independent residuals."""
    u=np.linspace(0,1,6)
    weights=np.array([math.comb(5,i)*u**i*(1-u)**(5-i) for i in range(6)]).T
    breaks=sorted({start,end,*[float(t) for t in spline['knots'] if start<t<end]})
    result=[]
    for lo,hi in zip(breaks,breaks[1:]):
        controls=np.linalg.solve(weights,evaluate(spline,lo+u*(hi-lo)))
        check=np.linspace(.05,.95,11)
        wb=np.array([math.comb(5,i)*check**i*(1-check)**(5-i) for i in range(6)]).T
        assert np.max(np.abs(wb@controls-evaluate(spline,lo+check*(hi-lo))))<1e-10
        result.append(dict(start=lo,end=hi,bernstein=controls))
    return result


def bisect(controls):
    level=np.asarray(controls,dtype=float)
    left=[level[0]];right=[level[-1]]
    while len(level)>1:
        level=(level[:-1]+level[1:])/2
        left.append(level[0]);right.append(level[-1])
    return np.array(left),np.array(right[::-1])


def audit(segments,height,centre=.15,radius=.019,tolerance=1e-9,max_depth=20):
    pending=[(np.asarray(s['bernstein']),float(s['start']),float(s['end']),0) for s in segments]
    checked=0;unresolved=False
    lower=np.array([centre-.015,-.5,-np.inf]);upper=np.array([centre+.015,.5,height])
    while pending:
        controls,start,end,depth=pending.pop();checked+=1
        if controls.shape!=(6,3) or not np.isfinite(controls).all() or end<=start:
            raise ValueError('Expected a finite quintic XYZ hull and a positive interval')
        centres=controls+np.array([0,0,radius])
        lo=centres.min(axis=0);hi=centres.max(axis=0)
        gap=np.maximum(np.maximum(lower-hi,lo-upper),0)
        # Convex-hull containment supplies lower bounds on clearance over the
        # complete interval. Tolerance admits only 1 nm of floating-point noise.
        if controls[:,2].min()>=-tolerance and np.linalg.norm(gap)>=radius-tolerance:
            continue
        left,right=bisect(controls)
        for t,tip in ((start,controls[0]),((start+end)/2,left[-1]),(end,controls[-1])):
            point=tip+[0,0,radius]
            point_gap=np.maximum(np.maximum(lower-point,point-upper),0)
            distance=min(tip[2],np.linalg.norm(point_gap)-radius)
            if distance < -tolerance:
                return dict(status='collision',witness_s=t,witness_clearance_m=float(distance),checked=checked)
        if depth==max_depth:
            unresolved=True
            continue
        mid=(start+end)/2
        pending.extend(((right,mid,end,depth+1),(left,start,mid,depth+1)))
    return dict(status='unknown' if unresolved else 'safe',witness_s='',witness_clearance_m='',checked=checked)


def audit_sweep(sweep,output=None):
    output=output or sweep
    output.mkdir(parents=True,exist_ok=True)
    trials=list(csv.DictReader((sweep/'trials.csv').open()))
    assert all(abs(float(r['obstacle_dx'])-.15)<1e-10 for r in trials), 'This audit uses the protocol bar at X = 0.15 m'
    accepted=[json.loads(s) for s in (sweep/'accepted.jsonl').read_text().splitlines()]
    groups={i:[] for i in range(len(accepted))}
    path=sweep/'hulls_instantiated.jsonl'
    for line in path.open():
        s=json.loads(line);groups[s['parent_index']].append(s)
    results={};counts=dict(safe=0,collision=0,unknown=0)
    for index,record in enumerate(accepted):
        segments=sorted(groups[index],key=lambda s:s['start'])
        start=.4-float(record['remaining'])
        assert segments and abs(segments[0]['start']-start)<1e-10
        assert abs(segments[-1]['end']-.4)<1e-10
        assert all(abs(a['end']-b['start'])<1e-10 for a,b in zip(segments,segments[1:]))
        result=audit(segments,float(record['height']))
        results[(round(record['height'],8),round(record['remaining'],8),int(record['trial']))]=result
        counts[result['status']]+=1
    assert len(results)==len(accepted), 'Duplicate accepted trial identity'
    rows=[]
    for trial in trials:
        key=(round(float(trial['height_m']),8),round(float(trial['remaining_s']),8),int(trial['trial']))
        result=results.get(key,dict(status='not_instantiated',witness_s='',witness_clearance_m='',checked=0))
        assert (key in results)==bool(int(trial['instantiated']))
        rows.append(dict(trial,full_curve_safe=int(result['status']=='safe'),**result))
    with (output/'full_clearance.csv').open('w') as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
    summary=dict(n=len(trials),instantiated=len(accepted),**counts,tolerance_m=1e-9,max_depth=20,
                 method='Adaptive Bernstein AABB / sphere-prism separation over complete remaining curve',
                 source_sha256={name:hashlib.sha256((sweep/name).read_bytes()).hexdigest()
                                for name in ('trials.csv','accepted.jsonl','hulls_instantiated.jsonl')})
    (output/'full_clearance_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    return summary


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sweep',type=Path)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    print(json.dumps(audit_sweep(args.sweep,args.output),indent=2))


if __name__=='__main__':main()
