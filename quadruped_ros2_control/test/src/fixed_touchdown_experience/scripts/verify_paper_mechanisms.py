#!/usr/bin/env python3
# 文件功能：独立复核论文机制实验的边界、连续性、Hermite 公式和比较代价。
# 输入输出：输入数据目录；输出 verification.json；--cost-only 输出 cost_verification.json。
"""Independent spline replay checks for production-library paper sweeps."""
import argparse
import csv
import json
from pathlib import Path
import re
import numpy as np
from plot_paper_mechanisms import validate
from plot_figures import evaluate


# 函数功能：按论文五次 Hermite 公式计算激活状态偏差的修正量，修正区间后归零。
def hermite_value(t, activation, delta, dp, dv, da):
    s = np.clip((np.asarray(t)-activation)/delta, 0, 1)[:, None]
    return ((1-10*s**3+15*s**4-6*s**5)*dp
            +delta*(s-6*s**3+8*s**4-3*s**5)*dv
            +delta**2*.5*s**2*(1-s)**3*da)


# 函数功能：检查固定 0.4 s 终端 p/v/a、可选激活边界及内部节点的 C2 连续性。
def check_curve(curve, old, boundary=None):
    lo, hi = curve['knots'][0], curve['knots'][-1]
    if abs(hi-.4) > 1e-12:
        raise ValueError('changed touchdown time')
    for derivative, tolerance in enumerate((1e-7,1e-6,1e-4)):
        if not np.allclose(evaluate(curve,[hi],derivative), evaluate(old,[hi],derivative),atol=tolerance,rtol=0):
            raise ValueError('changed terminal p/v/a')
        if boundary is not None and not np.allclose(evaluate(curve,[lo],derivative)[0],boundary[derivative],atol=tolerance,rtol=0):
            raise ValueError('wrong activation p/v/a')
    # Check C2 from both sides at interior knots; approach via nextafter avoids
    # a finite time increment that could turn a large jerk into apparent C2 error.
    for t in sorted(set(curve['knots']))[1:-1]:
        for derivative, tolerance in enumerate((1e-7,1e-6,1e-4)):
            left=evaluate(curve,[np.nextafter(t,lo)],derivative)
            right=evaluate(curve,[np.nextafter(t,hi)],derivative)
            if not np.allclose(left,right,atol=tolerance,rtol=0):
                raise ValueError('candidate lost C2 continuity')


# 函数功能：按新旧样条联合节点区间执行六点高斯积分，独立复算归一化位置与一至三阶导数差代价。
def evaluation_cost(curve, old, scales):
    """Independent Gauss quadrature of the explicitly declared comparison cost."""
    lo,hi=curve['knots'][0],curve['knots'][-1]
    cuts=sorted({lo,hi}|{t for c in (curve,old) for t in c['knots'] if lo<t<hi})
    nodes,weights=np.polynomial.legendre.leggauss(6)
    times=np.concatenate([.5*(a+b)+.5*(b-a)*nodes for a,b in zip(cuts,cuts[1:])])
    weights=np.concatenate([.5*(b-a)*weights for a,b in zip(cuts,cuts[1:])])/(hi-lo)
    values=np.zeros(len(times))
    for derivative,scale in enumerate(scales):
        delta=evaluate(curve,times,derivative)-evaluate(old,times,derivative)
        values+=np.sum((delta/scale)**2,axis=1)
    return float(weights@values)


# 函数功能：读取归档配置和曲线，每个种子确定性选择构造候选，核对 C++ 输出的比较代价。
def verify_cost(root):
    manifest=json.loads((root/'manifest.json').read_text())
    # The experiment's comparison functional uses a fixed 0.06 m scale;
    # terrainMaxCorrection limits QP motion and is a different quantity.
    position_scale=manifest.get('evaluation_position_scale_m',.06)
    if not np.isfinite(position_scale) or position_scale<=0:
        raise ValueError('comparison position scale must be finite and positive')
    scales=[position_scale]+[manifest[k] for k in ('velocity_limit','acceleration_limit','jerk_limit')]
    with (root/'trials.csv').open() as f:index={r['id']:r for r in csv.DictReader(f)}
    sources={};checked=set();maximum=0.
    with (root/'curves.jsonl').open() as stream:
        for line in stream:
            event=json.loads(line)
            if 'baseline' in event:sources[event['source']]=event['baseline'];continue
            row=index[str(event['id'])]
            if row['experiment']!='hermite':continue
            for name,field in (('raw','raw_evaluation_cost'),('planned','evaluation_cost')):
                if name not in event:continue
                value=float(row[field])
                if not np.isfinite(value):raise ValueError('constructed Hermite candidate has nonfinite cost')
                # Deterministic first duration per source; all rows checked finite.
                key=(event['source'],name)
                if key in checked:continue
                expected=evaluation_cost(event[name],sources[event['source']],scales)
                error=abs(value-expected);maximum=max(maximum,error)
                if error>1e-9*max(1.,abs(expected)):raise ValueError('C++ evaluation cost differs from independent integration')
                checked.add(key)
    return dict(checked_costs=len(checked),max_absolute_error=maximum,position_scale_m=scales[0])


# 函数功能：核对完整尝试与曲线事件的一一对应，对有效候选检查边界、Hermite 公式及导数上界。
def verify(root):
    with (root/'trials.csv').open() as f: rows=list(csv.DictReader(f))
    manifest=json.loads((root/'manifest.json').read_text());validate(rows,manifest)
    index={r['id']:r for r in rows};sources={};seen=set();checked=0
    with (root/'curves.jsonl').open() as f:
        for line in f:
            event=json.loads(line)
            if 'baseline' in event:
                sources[event['source']]=event['baseline'];continue
            key=str(event['id'])
            if key in seen or key not in index:raise ValueError('duplicate/unknown curve event')
            seen.add(key);r=index[key];old=sources[event['source']]
            if event['source'] != int(r['trial']):
                raise ValueError('curve uses a different paired baseline seed')
            for name in ('raw','planned','activated'):
                if name not in event:continue
                # QP failures may retain a partial candidate. Only raw construction,
                # successful plans and accepted activations claim valid boundaries.
                passed=name=='raw' or r['plan_pass' if name=='planned' else 'activation_pass']=='1'
                if not passed:continue
                curve=event[name]
                boundary=event['predicted'] if name=='planned' else event['measured']
                check_curve(curve,old,boundary);checked+=1
                if name=='raw':
                    t=np.linspace(float(r['activation_s']),.4,61)
                    delta=float(r['delta_s']);lo=float(r['activation_s'])
                    differences=[np.array(boundary[d])-evaluate(old,[lo],d)[0] for d in range(3)]
                    expected=evaluate(old,t)+hermite_value(t,lo,delta,*differences)
                    if not np.allclose(evaluate(curve,t),expected,atol=1e-8,rtol=0):
                        raise ValueError('raw Hermite differs from paper Eq.36')
                if name=='planned':
                    t=np.linspace(curve['knots'][0],.4,151)
                    for d,field in enumerate(('velocity_bound','acceleration_bound','jerk_bound'),1):
                        observed=np.abs(evaluate(curve,t,d)).max()
                        if observed>float(r[field])+1e-5:
                            raise ValueError('logged Bernstein derivative bound is violated')
            for flag,name in (('plan_pass','planned'),('activation_pass','activated')):
                if r[flag]=='1' and name not in event:raise ValueError('successful outcome without curve')
    if seen!=set(index):raise ValueError('missing curve events')
    return dict(attempts=len(rows),checked_curves=checked,physical_execution_verified=False)


# 函数功能：按 --cost-only 选择代价或曲线协议复核，将结果写入对应 verification JSON。
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('data',type=Path)
    p.add_argument('--cost-only',action='store_true');args=p.parse_args()
    result=verify_cost(args.data) if args.cost_only else verify(args.data)
    filename='cost_verification.json' if args.cost_only else 'verification.json'
    (args.data/filename).write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))


if __name__=='__main__':main()
