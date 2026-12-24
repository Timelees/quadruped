"""Offline comparison of recorded stair10cm terrain profiles and Gazebo geometry."""
import json
import sys
from pathlib import Path
import numpy as np


def report(folder):
    g = np.loadtxt(folder/'Ground_Truth.csv', delimiter=',')
    z = np.load(folder/'profiles.npy')
    # Only the offline score knows the world coordinates and ground truth.
    tilt = np.degrees(np.arccos(np.clip(1-2*(g[:,5]**2+g[:,6]**2), -1, 1)))
    t = np.flatnonzero(tilt>35)
    result = dict(end=g[-1,2:5].tolist(), max_tilt_deg=float(tilt.max()),
                  tilt35_s=float(g[t[0],1]) if t.size else None,
                  reached_platform=bool(np.any((g[:,2]>4.55)&(g[:,4]>.9)&(tilt<20))),
                  finished=bool(g[-1,2]>8.5 and .22<g[-1,4]<.35 and not t.size))
    # First crossings before loss of stability. Exclude incomplete sections.
    stable = g[:t[0]] if t.size else g
    for section,lo,hi in [('flat',.35,1.25),('ascent',2.25,4.35),('descent',6.35,8.15)]:
        start = np.flatnonzero(stable[:,2] >= lo)
        end = np.flatnonzero(stable[:,2] >= hi)
        elapsed = stable[end[0],1]-stable[start[0],1] if start.size and end.size else 0.
        result[section+'_mps'] = round(float((hi-lo)/elapsed),4) if elapsed>0 else None
    if (folder/'wbc.npy').exists():
        w = np.load(folder/'wbc.npy')
        clouds = np.load(folder/'returns.npy')
        evidence = np.load(folder/'evidence.npy')
        assert np.array_equal(z[:,0],evidence[:,0])
        np.testing.assert_allclose(z[:,:4],evidence[:,:4])
        log = (folder/'launch.log').read_text(errors='replace').split('user interrupted')[0]
        graph = json.loads((folder/'graph.json').read_text())
        assert graph['/Ground_Truth']['sub'] == ['stair_recorder']
        assert 'elevation_mapping' in graph['/d430/depth/points']['sub']
        assert 'Using invariant_ekf_mo estimator' in log
        walking = w[(w[:,78]*1e9 >= g[0,0]+6e9)]
        result['stair_trot'] = 'Switch to gait: stair_trot' in log
        result['planned_stance_fraction'] = float(np.mean(walking[:,1] == 15))
        # Diagnostic threshold only. It never changes contact estimation.
        samples = np.searchsorted(g[:,0],w[:,78]*1e9).clip(0,len(g)-1)
        x = g[samples,2]
        # Last swing frame before scheduled hind-leg support. Compare
        # the landing target to actual foot height at planned lift-off.
        shortfalls = []
        for leg in (2,3):
            swing = (w[:,1].astype(int) & (8 >> leg)) == 0
            actual = w[:,30+12*leg:33+12*leg]
            planned = w[:,228+6*leg:231+6*leg]
            idx = np.flatnonzero(swing[:-1] & ~swing[1:])
            idx = idx[(samples[idx]<len(stable)) & (x[idx]>2.) & (x[idx]<4.7)]
            lift = np.flatnonzero(swing & ~np.r_[False,swing[:-1]])
            start = lift[np.searchsorted(lift,idx,side='right')-1]
            rise = planned[idx,2]-actual[start,2]
            idx = idx[(rise>.045) & (rise<.16)]
            shortfalls.extend((planned[idx,0]-actual[idx,0])*1000)
        result['hind_rises'] = len(shortfalls)
        result['hind_max_shortfall_mm'] = round(float(max(0.,max(shortfalls))),1) if shortfalls else None
        for section,lo,hi in [('up',2.0,4.4),('down',6.1,8.3)]:
            window = (x>lo)&(x<hi)
            if window.any():
                n = np.sum(w[window,79:83]>8,axis=1)
                result[section+'_low_support_pct'] = round(float(100*np.mean(n<2)),2)
        result.update(wbc_frames=len(w),wbc_invalid=int(np.sum(w[:,5]!=1)),
                      safety_unavailable_logs=log.count('Swing safety filter unavailable'),
                      uncertified_logs=log.count('fallback=nominal_uncertified'),
                      map_frames=len(z), max_map_gap_s=float(np.diff(z[:,0]).max()/1e9),
                      cloud_frames=len(clouds),median_valid_returns=float(np.median(clouds[:,1])))
        # Camera shadows remain unknown in the conservative collision layer.
        ahead = (np.arange(z.shape[1]-4)+.5-(z.shape[1]-4)/2)*z[:,3,None]
        roi = (z[:,1,None]+g[0,2]>6.0)&(z[:,1,None]+g[0,2]<7.8)&(ahead>.35)&(ahead<.85)
        if roi.any():
            result['unknown_in_collision_layer_fraction'] = float(np.mean(~np.isfinite(evidence[:,4:][roi])))
    if t.size:
        z = z[z[:,0] <= g[t[0],0]]  # Exclude maps acquired after a fall.
    for name, first, sign in [('up',2.25,1),('down',6.35,-1)]:
        stats = []
        for i in range(7):
            center = first+.3*i+.15
            vals = []
            for row in z:
                dx = center - (row[1]+g[0,2])
                if not .35 <= dx <= .85:
                    continue
                h = row[4:]
                x = (np.arange(len(h))+.5-len(h)/2)*row[3]-dx
                patches = [h[np.abs(x+shift)<.06] for shift in (.3,0)]
                if all(np.isfinite(v).sum()>=3 for v in patches):
                    vals.append(sign*(np.nanmedian(patches[1])-np.nanmedian(patches[0])))
            stats.append([len(vals),round(float(np.median(vals)*1000),1) if vals else None,
                          int(np.sum(np.abs(np.asarray(vals)-.1)<.02))])
        result[name]=stats
    (folder/'course.json').write_text(json.dumps(result,indent=2)+'\n')
    print(folder,result)


if __name__ == '__main__':
    for arg in sys.argv[1:]:
        report(Path(arg))
