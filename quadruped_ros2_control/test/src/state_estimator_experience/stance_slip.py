"""CyberDog flat-floor slip from Gazebo body truth, joint angles and foot loads."""
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation


def foot_pose(body, angles, leg):
    # cyberdog_description/xacro/leg.xacro, FL FR RL RR
    side = 1 if leg % 2 == 0 else -1
    front = 1 if leg < 2 else -1
    hip, thigh, calf = angles.T
    abad = Rotation.from_euler('x', hip)
    upper = abad * Rotation.from_euler('y', thigh)
    lower = abad * Rotation.from_euler('y', thigh + calf)
    p = ([front*.164, side*.042, 0] + abad.apply([0, side*.094, 0])
         + upper.apply([0, 0, -.12]) + lower.apply([.0055, 0, -.17391]))
    base = Rotation.from_quat(body[:, 4:8])
    return body[:, 1:4] + base.apply(p), base * lower


def report(path):
    body = np.load(path)
    joints = np.load(path.with_suffix('.joints.npy'))
    wbc = np.load(path.with_suffix('.wbc.npy'))
    times = wbc[:, 78] - int(path.with_suffix('.start').read_text())*1e-9 - 6
    t = body[:, 0]
    dt = np.diff(t)
    print(path, 'end xyz', body[-1, 1:4], 'QP invalid', np.sum(wbc[:, 5] == 0))
    samples = []
    approach = []
    end = float(path.with_suffix('.duration').read_text())
    for leg in range(4):
        q = np.column_stack([np.interp(t, joints[:, 0], joints[:, i])
                             for i in range(1+3*leg, 4+3*leg)])
        p, rot = foot_pose(body, q, leg)
        # Material point at the bottom of the rolling sphere, world frame.
        angle = (rot[1:] * rot[:-1].inv()).as_rotvec()
        ds = np.diff(p, axis=0) + np.cross(angle, [0, 0, -.019])
        force = np.interp(t, times, wbc[:, 79+leg])
        contact = (force > 3) & (p[:, 2] < .020) & (t >= 0) & (t <= end)
        loaded = (force > 15)
        speed = np.linalg.norm(ds[:, :2], axis=1)/dt
        # Last complete sample before first loaded contact following >=50 ms in air.
        for k in np.flatnonzero(contact[1:] & ~contact[:-1]):
            if k > 10 and not contact[k-10:k].any():
                approach.append(speed[k-1])
        keep = contact[1:] & contact[:-1] & (dt <= .008)
        x = p[:-1, 0]
        ice = (x >= 2) & (x < 12) & ((x-2) % 3 < 1)
        if path.stem == 'friction':
            ice[:] = True
        samples.append(np.column_stack((ice, dt, speed, loaded[1:] & loaded[:-1]))[keep])
    print('approach count, median and p95 m/s', len(approach), np.round(np.percentile(approach,[50,95]),3))
    data = np.vstack(samples)
    for i, name in enumerate(('normal','low')):
        for load, mask in [('contact', data[:,3]>=0), ('loaded', data[:,3]>0)]:
            _, dt, v, _ = data[(data[:,0] == i) & mask].T
            if len(dt):
                print(name, load, 'foot seconds, mean mm/s, p95 mm/s, % >100 mm/s',
                      np.round([dt.sum(), 1000*np.average(v,weights=dt), 1000*np.percentile(v,95),
                                100*dt[v > .1].sum()/dt.sum()], 3))


if __name__ == '__main__':
    for arg in sys.argv[1:]:
        report(Path(arg))
