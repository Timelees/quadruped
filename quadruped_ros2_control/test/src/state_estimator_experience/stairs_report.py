"""Score a stairs.py recording, using the shared 1 m local RPE protocol."""
from pathlib import Path
import json
import sys
import numpy as np
from metrics import evaluate, rotation
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def report(folder):
    def read(name):
        return np.loadtxt(folder/(name+'.csv'), delimiter=',')
    trial = json.loads((folder/'trial.json').read_text())
    gt, est, pose, tf = map(read, ['Ground_Truth','odom','pose','tf'])
    maps = read('maps')
    if 'Using invariant_ekf_mo estimator' not in (folder/'launch.log').read_text(errors='replace'):
        raise ValueError('InEKF-MO was not confirmed in the launch log')
    # Visualizer stamps use the live simulation clock, which can differ from
    # the controller tick. Match actual translations, then verify rotations.
    by_position = {tuple(r[2:5]): r for r in est}
    matched = np.stack([by_position[tuple(r[2:5])] for r in tf])
    np.testing.assert_allclose(rotation(matched[:,5:]),rotation(tf[:,5:]),atol=1e-9)
    _, i, j = np.intersect1d(est[:,0], pose[:,0], return_indices=True)
    assert np.array_equal(est[i,2:],pose[j,2:]) and len(i)>.99*len(est)
    _, i, j = np.intersect1d(gt[:,0], est[:,0], return_indices=True)
    raw = np.column_stack((gt[i,1:],est[j,2:]))
    origin = raw[0,1:3].copy()
    raw[:,1:3] -= origin
    a = raw[(raw[:,0]>=0)&(raw[:,0]<=trial['duration'])].copy()
    # The first riser starts at x=2.25 and the level landing starts at 4.35.
    start, end = [np.flatnonzero(a[:,1]+origin[0]>=x)[0] for x in (2.25,4.35)]
    stairs = a[start:end+1].copy()
    stairs[:,0] -= stairs[0,0]
    scores = dict(origin_xy_m=origin.tolist(), stair_interval_s=a[[start,end],0].tolist(),
                  stair_gain_m=a[end,3]-a[start,3], final_gt_xyz_m=a[-1,1:4].tolist(),
                  stair=evaluate(stairs,stairs[-1,0]), motion=evaluate(a,trial['duration']),
                  map_count=len(maps), tf_count=len(tf), pose_count=len(pose),
                  max_tf_stamp_delta_ms=np.max(np.abs(matched[:,0]-tf[:,0]))/1e6,
                  aligned_samples=len(raw))
    print(json.dumps(scores,indent=2))
    (folder/'scores.json').write_text(json.dumps(scores,indent=2)+'\n')
    plot(a,start,end,folder,origin)


def plot(a,start,end,folder,origin):
    plt.rcParams.update({'font.family':['Noto Sans CJK JP','DejaVu Sans'],
                         'font.size':10, 'axes.spines.top':False,'axes.spines.right':False,
                         'axes.edgecolor':'#9cabb6','text.color':'#203849','axes.labelcolor':'#203849',
                         'xtick.color':'#425966','ytick.color':'#425966','pdf.fonttype':42})
    fig,(side,lateral,err)=plt.subplots(3,1,figsize=(10,7.3),height_ratios=[2.2,1,1])
    fig.subplots_adjust(top=.85,bottom=.095,left=.1,right=.97,hspace=.52)
    fig.text(.1,.94,'七级台阶上的机身轨迹',fontsize=18,weight='bold')
    fig.text(.1,.89,'InEKF-MO 闭环感知运动    /    单级高 10 cm    /    阴影为机身通过楼梯的区间',fontsize=10)
    # Convert both trajectories to Gazebo XY for drawing the static stair geometry.
    x = a[:,1]+origin[0]
    for ax in (side,lateral,err):
        ax.grid(axis='y',color='#dce4ea',lw=.6)
        ax.set_axisbelow(True)
    for ax in (side,lateral):
        ax.set_xlim(-.05,max(4.6,x.max()+.04))
        ax.axvspan(2.25,4.35,color='#edf5fa',zorder=-2)
    steps = np.r_[-.1,2.25+.3*np.arange(7),6.35]
    heights = np.r_[0,.1*np.arange(1,8),.7]
    side.fill_between(steps,heights,step='post',color='#d3dfe5')
    side.step(steps,heights,where='post',lw=1,color='#8499a7')
    for c,col,ls,lw,label in [(1,'#185678','-',2.5,'Gazebo 真值'),(8,'#d75316','--',1.4,'InEKF-MO')]:
        side.plot(a[:,c]+origin[0],a[:,c+2],ls,color=col,lw=lw,label=label)
        lateral.plot(a[:,c]+origin[0],(a[:,c+1]+origin[1])*1000,ls,color=col,lw=lw)
    side.set_ylim(0,1.12)
    side.set_ylabel('机身高度 Z (m)')
    side.legend(loc='upper left',ncol=2,frameon=False)
    lateral.set_ylabel('横向位置 Y (mm)')
    lateral.set_xlabel('前进位置 X (m)')
    err.axvspan(a[start,0],a[end,0],color='#edf5fa')
    err.plot(a[:,0],1000*np.linalg.norm(a[:,1:4]-a[:,8:11],axis=1),lw=1.1,color='#097e72')
    err.set(xlim=(0,a[-1,0]),xlabel='前进指令发出后的时间 (s)',ylabel='三维位置误差 (mm)')
    err.set_ylim(bottom=0)
    for ext in ('png','pdf'):
        fig.savefig(folder/('trajectory.'+ext),dpi=240)
    plt.close(fig)


if __name__ == '__main__':
    report(Path(sys.argv[1]))
