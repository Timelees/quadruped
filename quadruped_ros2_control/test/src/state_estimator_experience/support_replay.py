"""Offline proxy of StairBalance. Logs contain MRT attempts, not active policy stamps."""
import csv
import json
from pathlib import Path
import re
import sys
import numpy as np


def replay(d):
    w = np.load(d/'wbc.npy')
    t, mode = w[:,0], w[:,1].astype(int)
    o = np.loadtxt(d/'odom.csv', delimiter=',')
    idx = np.searchsorted(o[:,0], w[:,78]*1e9, side='right')-1
    x,y,z,q = o[idx,5:9].T
    yaw = np.arctan2(2*(q*z+x*y),1-2*(y*y+z*z))
    pitch = np.arcsin(np.clip(2*(q*y-z*x),-1,1))
    roll = np.arctan2(2*(q*x+y*z),1-2*(x*x+y*y))
    log = (d/'launch.log').read_text(errors='replace')
    attempts = np.array(re.findall(r'MRT transport release now=([\d.]+) source=([\d.]+)',log),float)
    report = json.loads((d/'handoff.json').read_text())
    course = json.loads((d/'course.json').read_text())
    # Truth only defines the scoring window, never the balance features.
    g = np.loadtxt(d/'Ground_Truth.csv',delimiter=',')
    tilt = np.degrees(np.arccos(np.clip(1-2*(g[:,5]**2+g[:,6]**2),-1,1)))
    end = np.flatnonzero((tilt>=35)|((g[:,2]>4.55)&(g[:,4]>.9)&(tilt<20)))
    stop = g[end[0] if len(end) else -1,0]*1e-9
    start = g[np.flatnonzero(g[:,2]>2)[0],0]*1e-9
    outcome = 'pass' if report['passed'] else 'fall' if course['tilt35_s'] is not None else 'timeout'
    dynamic = 'Dynamic stair support enabled' in log
    events = []
    for h in np.flatnonzero(np.isin(mode[:-1],[6,9]) & (mode[1:]==15))+1:
        a = 0 if mode[h-1]==9 else 1
        b = 3-a
        for k in range(max(10,h-40),h):
            remaining = t[h]-t[k]
            if not (.065-1e-8 <= remaining <= .18+1e-8 and start <= w[k,78] <= stop): continue
            if mode[k] != mode[h-1] or idx[k-10]<0 or not w[k,5]: continue
            dt = t[k]-t[k-10]
            if not .025 <= dt <= .10: continue
            front,hind = w[k-3:k+1,[79+a,79+b]].mean(0)
            if front+hind <= 15: continue
            share = front/(front+hind)
            p = w[k,30:78].reshape(4,12)[:,:3]
            com = w[k,222:225]
            height = com[2]-share*p[a,2]-(1-share)*p[b,2]
            if not .10 < height < .55: continue
            fw = np.array([np.cos(yaw[k]), np.sin(yaw[k])])
            line = p[a,:2]-p[b,:2]
            if fw@line <= .10: continue
            v = (com[:2]-w[k-10,222:224])/dt
            delta = com[:2]+np.sqrt(height/9.81)*v-p[b,:2]
            rear = fw@delta
            u = np.clip(rear/(fw@line),float(hind<8 and front>=8),float(front>=8))
            lat = np.array([-fw[1],fw[0]])@(delta-u*line)
            def trend(angle):
                return angle[k]+min(remaining,.08)*(angle[k]-angle[k-10])/dt
            tipping = trend(pitch)<-.30 or abs(trend(roll))>.075
            weak = share<.30 or min(front,hind)<8
            if not ((rear<.09 and (tipping or (weak and abs(lat)>.045))) or
                    (abs(lat)>.09 and (tipping or weak or fw@v<.04))): continue
            # Prior attempt is an optimistic proxy for active policy age.
            j = np.searchsorted(attempts[:,0],t[k]+1e-8)-1
            if j<0: continue
            age = t[k]-(w[k,-1] if dynamic else attempts[j,1])
            lift = t[h]+.12
            ok = (attempts[:,1]>=t[k]-1e-8)&(attempts[:,1]<=t[k]+.050001)
            left = lift-attempts[:,1]
            ok &= (left>=.179999)&(left<=.300001)&(left>age+.03)&(attempts[:,0]<lift)
            events.append((h,k,remaining,rear,lat,age,ok.any()))
    good = [e for e in events if e[-1]]
    first = events[0] if events else None
    return [d.parent.name[7:],outcome,'walk' if report.get('single') else 'diagonal',
            len({e[0] for e in events}),len({e[0] for e in good}),
            sum(1 for h in {e[0] for e in good if stop-w[e[1],78]<=1.}),
            *([round(first[2]*1000),round(first[3]*1000),round(first[4]*1000),round(first[5]*1000),
               round((stop-w[first[1],78])*1000)] if first else ['']*5)]


if __name__ == '__main__':
    root = Path(sys.argv[1])
    with (root/'support_replay.csv').open('w') as out:
        writer = csv.writer(out)
        writer.writerow(['trial','outcome','gait','flagged_swings','timing_opportunities',
                         'opportunities_last_second','first_lead_ms','rear_mm','lateral_mm','age_proxy_ms','to_stop_ms'])
        for file in sorted(root.glob('handoff*/data/handoff.json'), key=lambda f:int(f.parents[1].name[7:])):
            writer.writerow(replay(file.parent))
