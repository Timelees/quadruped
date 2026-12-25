"""Grade one ascent using truth offline, then inspect support transfers."""
from pathlib import Path
import json
import sys
import numpy as np


def measure(folder):
    w = np.load(folder/'wbc.npy')
    g = np.loadtxt(folder/'Ground_Truth.csv', delimiter=',')
    report = json.loads((folder/'course.json').read_text())
    log = (folder/'launch.log').read_text(errors='replace')
    assert 'Asynchronous stair MPC horizon 0.700 s' in log
    walk = 'Switch to gait: stair_walk' in log
    variant = folder.parent/'variant'
    if variant.exists():
        name = variant.read_text().strip()
        assert walk == (name == 'walk')
        assert ('Dynamic stair support enabled' in log) == (name == 'dynamic')
        assert ('Stair capture step enabled, timing=1' in log) == (name in ('capture','rear','dynamic'))
    elif not walk:
        assert 'Stair capture step enabled, timing=1' in log
    assert report['stair_trot'] or walk
    x, y, z, q = g[:,5:9].T
    roll = np.degrees(np.arctan2(2*(q*x+y*z), 1-2*(x*x+y*y)))
    tilt = np.degrees(np.arccos(np.clip(1-2*(x*x+y*y), -1, 1)))
    platform = (g[:,2]>4.55) & (g[:,4]>.9) & (tilt<20)
    end = np.flatnonzero(platform | (tilt>=35))
    stop = end[0] if end.size else len(g)-1
    mask = (g[:,2]>2) & (np.arange(len(g))<=stop)
    j = np.searchsorted(g[:,0],w[:,78]*1e9).clip(0,len(g)-1)
    window = mask[j] & (w[:,78]*1e9 <= g[stop,0])
    if not window.any():
        raise ValueError(f'{folder}: no WBC data on approach')
    t = w[:,0]
    mode = w[:,1].astype(int)
    f = w[:,79:83]
    pitch = np.degrees(np.arcsin(np.clip(2*(q*y-x*z),-1,1)))
    rows = []
    starts = np.flatnonzero((mode[:-1]!=15) & (mode[1:]==15))
    for h in np.flatnonzero(window[:-1] & (mode[:-1]==15) & np.isin(mode[1:],[6,9])):
        legs = np.flatnonzero(mode[h+1] & np.array([8,4,2,1]))
        old = np.where(~np.isin(np.arange(4),legs))[0]
        # Mean of the last 30 ms, with both outgoing feet shown separately.
        # Straight ascent along world X. Estimate velocity using past samples only.
        index = np.searchsorted(starts,h)
        if index == 0 or starts[index-1] < 10:
            continue
        k = np.arange(starts[index-1]+1,h+1)
        vx = (w[k,222]-w[k-10,222])/(t[k]-t[k-10])
        lead = w[k,222]-w[k,30+12*legs[1]]
        cp = lead + np.sqrt(.28/9.81)*vx
        rows.append([t[h],g[j[h],2],mode[h+1],*f[h-5:h+1,legs].mean(0),
                     *f[h-5:h+1,old].mean(0),*roll[j[[h-20,h,min(h+20,len(j)-1)]]],
                     pitch[j[h]],1000*lead[-1],vx[-1],1000*cp[-1],
                     1000*cp.min(),vx.min()])
    np.savetxt(folder/'handoff.csv',rows,fmt='%.4f',delimiter=',',
               header='time,x,mode,in_front,in_hind,out_front,out_hind,roll_minus100,roll,roll_plus100,pitch,com_ahead_of_hind_mm,com_vx_mps,cp_ahead_of_hind_mm,overlap_min_cp_mm,overlap_min_vx_mps')
    data=dict(passed=bool(platform[stop] and not report['wbc_invalid']),roll=round(float(max(abs(roll[mask]))),2),
              low=round(float(100*np.mean((f[window]>8).sum(1)<2)),2),speed=report['ascent_mps'],
              invalid=report['wbc_invalid'],weak=sum(int(min(r[3:5])<8) for r in rows),events=len(rows))
    if 'Dynamic stair support enabled' in log:
        data['dynamic_plans'] = log.count('Dynamic support now=')
    if rows:
        data['min_cp_mm'] = round(float(min(r[13] for r in rows)),2)
        data['overlap_min_cp_mm'] = round(float(min(r[14] for r in rows)),2)
        data['weak_rear_margin'] = sum(int(r[3]<8 and r[13]<16) for r in rows)
    single = np.isin(mode,[7,11,13,14])
    if walk:
        assert single[window].any()
    if single[window].any():
        assert np.all(single[window] | (mode[window]==15))
        changes = np.flatnonzero(window[:-1] & (mode[:-1]==15) & single[1:])
        contacts = []
        for h in changes:
            index = np.searchsorted(starts,h)
            if index == 0:
                continue
            prior = starts[index-1]
            incoming = np.flatnonzero((mode[prior] & np.array([8,4,2,1])) == 0)
            if len(incoming) != 1:
                continue
            leg = incoming[0]
            contacts.append([t[h],g[j[h],2],leg,f[h-5:h+1,leg].mean(),roll[j[h]],1000*(t[h]-t[prior])])
        np.savetxt(folder/'walk.csv',contacts,fmt='%.4f',delimiter=',',
                   header='time,x,incoming_leg,incoming_N,roll,overlap_ms')
        data.update(weak=sum(int(r[3]<8) for r in contacts),events=len(contacts),single=True)
    if 'stair_balance: true' in (folder.parent/'share/cyberdog_description/config/gazebo.yaml').read_text():
        assert w.shape[1] == 257
        correction = w[window,256]
        assert np.max(abs(correction)) <= 24.0001
        data.update(active=int(np.count_nonzero(correction)),peak=round(float(max(abs(correction))),2))
    print(folder.parent.name,data)
    (folder/'handoff.json').write_text(json.dumps(data,indent=2)+'\n')
    return data


if __name__=='__main__':
    for trial in sys.argv[1:]:
        measure(Path(trial))
