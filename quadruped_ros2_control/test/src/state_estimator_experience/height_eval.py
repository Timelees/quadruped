"""Evaluate a paired --compare-height run. XY reference is set before standing."""
from pathlib import Path
import sys
import json
import re
import numpy as np
from ablation import load, save, CASES, DURATIONS, FIELDS, evaluate


def coordinates(raw, xy):
    # Use one shared pre-stand ground truth origin. Never fit a transform to the estimates.
    if abs(raw[0,0]+6) > .01:
        raise ValueError("Missing origin sample")
    local = raw.copy()
    local[:,1:3] -= raw[0,1:3] - xy
    return local


def analyze(folder, route, seconds):
    load(folder, route, seconds)
    raw = np.load(folder/f'{route}.npy')
    extra = np.load(folder/f'{route}.height.npy')
    aux = np.load(folder/f'{route}.variants.npy')
    if extra.shape != (len(raw),43) or not np.isfinite(extra).all():
        raise ValueError("Invalid paired data")
    cfg = (folder/'share/cyberdog_description/config/ocs2/task.info').read_text()
    xy = np.array([float(re.search(r'(?m)^ +initial'+k+r' +([^ ]+)',cfg)[1]) for k in 'XY'])
    local = coordinates(raw,xy)
    rows = []
    poses = {'KF':(extra[:,32:39],aux[:,:7]), 'A':(extra[:,:7],raw[:,8:15]),
             'F':(extra[:,16:23],aux[:,71:78])}
    mask = (raw[:,0]>=0)&(raw[:,0]<=seconds)
    for name,pair in poses.items():
        for model,pose in zip(('fixed','local'),pair):
            a = evaluate(np.column_stack([local[:,:8],pose]),seconds)
            b = evaluate(np.column_stack([raw[:,:8],pose]),seconds)
            assert np.allclose([a[k] for k in FIELDS[1:]],[b[k] for k in FIELDS[1:]],atol=1e-9)
            rows.append(dict(route=route, mode=name, height=model,
                             **{k:a[k] for k in FIELDS}, raw_ATE_pos=b['ATE_pos'],
                             z_rmse=np.sqrt(np.mean((pose[mask,2]-raw[mask,3])**2))))
    origin = dict(route=route,world_x=raw[0,1],world_y=raw[0,2],odom_x=xy[0],odom_y=xy[1])
    return rows,origin,(local[mask],extra[mask,39:],{k:[p[mask] for p in pair] for k,pair in poses.items()})


def render(samples,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,
                         'axes.spines.top':False,'axes.spines.right':False,
                         'axes.edgecolor':'#bccbd6','text.color':'#183347'})
    fig,axes=plt.subplots(4,1,figsize=(11,9),sharex=True)
    fig.subplots_adjust(top=.9,left=.09,right=.97,bottom=.08,hspace=.36)
    fig.suptitle('起伏地面  /  支撑高度与机身垂向误差',fontsize=19)
    data,h,poses=samples
    t=data[:,0]
    for z,label in zip(h.T,['FL','FR','RL','RR']):
        axes[0].plot(t,1000*z,label=label,lw=1.2)
    axes[0].set_title('ESKF 各足锁定的支撑高度（摆动期清零）',loc='left')
    axes[0].legend(ncol=4,frameon=False,loc='upper right',bbox_to_anchor=(1,1.29))
    for ax,name in zip(axes[1:],poses):
        for p,col,label in zip(poses[name],['#c26823','#00776e'],['固定零地面','局部足高']):
            ax.plot(t,(p[:,2]-data[:,3])*1000,color=col,label=label,lw=1.35)
        ax.set_title({'KF':'KF','A':'ESKF','F':'ESKF + STA F'}[name]+'    估计 Z − Gazebo Z',loc='left')
        ax.axhline(0,color='#263c51',lw=.6)
    axes[1].legend(frameon=False,ncol=2,loc='upper right',bbox_to_anchor=(1,1.29))
    for ax in axes:
        ax.set_ylabel('mm')
        ax.set_xlim(t[0],t[-1])
        ax.grid(color='#e3ebef')
    axes[-1].set_xlabel('仿真时间（s）')
    fig.savefig(out/'uneven.png',dpi=160)
    plt.close(fig)


def viewer(plots, out):
    template=Path(__file__).with_name('deviation.html').read_text()
    template=template.replace("八种估计器使用同一批传感器样本。","0 后缀为固定地面，其他为局部足高。A 为 ESKF，F 为 ESKF + STA。")
    template=template.replace("位置未经起点对齐","真值按站立前首帧 XY 统一转换到 odom，保留高度、姿态及准备阶段漂移")
    template=template.replace("世界系 XY","里程计系 XY").replace("F / G","F / F0")
    template=template.replace("['F','G']","['F','F0']").replace("g.n==='G'","g.n.endsWith('0')")
    i=template.index("names=['KF'")
    j=template.index('\n',i)
    template=template[:i]+"""names=['KF','KF0','A','A0','F','F0'],
colors=['#764086','#b87bc1','#c36000','#d3974c','#007467','#399eab'],
labels=['KF 局部','KF 固定','ESKF 局部','ESKF 固定','STA 局部','STA 固定'];"""+template[j:]
    (out/'index.html').write_text(template.replace('/*DATA*/{}',json.dumps(plots,separators=(',',':'),allow_nan=False)))


def main(root,out):
    plots = {}
    out.mkdir(exist_ok=True,parents=True)
    rows,origins,means = [],[],[]
    for route,duration in {**DURATIONS,**dict.fromkeys(CASES,16)}.items():
        folder=(root if route in DURATIONS else root/route)/'compare'
        result,origin,samples=analyze(folder,route,duration)
        data,_,poses = samples
        ix=np.linspace(0,len(data)-1,min(len(data),1501),dtype=int)
        graph=dict(t=data[ix,0].round(5).tolist(),gt=data[ix,1:4].round(6).tolist(),error={},metrics={})
        for row in result:
            key=row['mode']
            fixed=row['height']=='fixed'
            pose=poses[key][0 if fixed else 1]
            name=key+('0' if fixed else '')
            graph['error'][name]=((pose[ix,:3]-data[ix,1:4])*1000).round(5).tolist()
            graph['metrics'][name]=[row[k] for k in FIELDS]
        plots[route]=graph
        rows.extend(result)
        origins.append(origin)
        if route=='uneven':
            render(samples,out)
    for group,routes in [('flat',DURATIONS),('stress',CASES)]:
        for name in ('KF','A','F'):
            for model in ('fixed','local'):
                subset=[r for r in rows if r['route'] in routes and r['mode']==name and r['height']==model]
                means.append(dict(group=group,mode=name,height=model,**{
                    k:np.mean([r[k] for r in subset]) for k in FIELDS+['raw_ATE_pos','z_rmse']}))
    save(out/'paired.csv',rows)
    save(out/'origins.csv',origins)
    save(out/'means.csv',means)
    viewer(plots,out)
    repeats = []
    for folder in [root/'uneven', *sorted(root.glob('repeat*'))]:
        seed = (folder/'compare/seed.txt').read_text().strip()
        if not (folder/'compare/uneven.npy').exists():
            raise ValueError(f'Incomplete repeat {folder}')
        try:
            results = analyze(folder/'compare','uneven',16)[0]
        except ValueError as exc:
            if 'Unstable run' not in str(exc):
                raise
            results = [dict.fromkeys(rows[0],'')]
            status = 'unstable'
        else:
            status = 'ok'
        for r in results:
            repeats.append(dict(run=folder.name,seed=seed,status=status,**r))
    save(out/'repeats.csv',repeats)


if __name__=='__main__':
    main(*map(Path,sys.argv[1:]))
