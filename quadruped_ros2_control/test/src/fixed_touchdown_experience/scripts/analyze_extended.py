#!/usr/bin/env python3
# 文件功能：分析 Gazebo 导出的 WBC 模型，复算物理输入集合、HOCBF 残差及所选摆动。
# 输入输出：输入扩展数据目录中的 wbc.jsonl、摆动与控制器记录；输出 selected_control.csv、input_slice.json、hocbf_planes.csv 等分析表。
"""Audit raw WBC matrices and project a real acceleration slice. Use system SciPy.
Run with PYTHONNOUSERSITE=1 /usr/bin/python3; no controller parameters are tuned here.
"""
import argparse
import csv
import hashlib
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull


# 函数功能：逐行读取 JSONL 快照，返回按原始顺序排列的记录列表。
def load(path):return [json.loads(line) for line in path.read_text().splitlines()]
# 函数功能：按首条记录的字段顺序写出非空分析表。
def write_csv(path,rows):
    assert rows
    with path.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
# 函数功能：将快照中指定字段恢复为浮点 NumPy 数组。
def arr(s,key):return np.array(s[key],dtype=float)
# 函数功能：将指定快照字段恢复为一维浮点向量。
def vec(s,key):return arr(s,key).reshape(-1)


# 函数功能：由完整 WBC 快照构造指定腿的物理等式、不等式和足端加速度映射；保留接触力、力矩及修正储备。
def physical(s,leg):
    q=vec(s,'q');base=vec(s,'baseline');n=len(q);nm=arr(s,'J').shape[1]
    E=arr(s,'E');e=vec(s,'e');D=arr(s,'D');d=vec(s,'d')
    if not s['actuator_valid']:return None
    # Exactly the actuator, body/support and swing reserves used by safety WBC.
    E=np.vstack([E,np.eye(n)[:6]]);e=np.r_[e,base[:6]]
    idx=np.arange(nm,nm+12);force=np.eye(n)[idx]
    torque=np.eye(n)[-12:]
    D=np.vstack([D,torque,-torque,force,-force])
    d=np.r_[d,vec(s,'torque_upper'),-vec(s,'torque_lower'),base[idx]+s['force_delta'],-base[idx]+s['force_delta']]
    J=arr(s,'J');G=np.zeros((12,n));G[:,:nm]=J;drift=vec(s,'drift')
    swing=[i for i,bit in enumerate([8,4,2,1]) if not s['mode']&bit]
    ids=np.concatenate([np.arange(3*i,3*i+3) for i in swing]) if swing else np.array([],dtype=int)
    if len(ids):
        D=np.vstack([D,G[ids],-G[ids]]);d=np.r_[d,G[ids]@base+s['accel_delta'],-G[ids]@base+s['accel_delta']]
    return E,e,D,d,G[3*leg:3*leg+3],drift[3*leg:3*leg+3]


# 函数功能：调用 HiGHS 求解给定等式和不等式约束下的线性规划，返回求解状态与完整变量见证。
def lp(c,E,e,D,d):
    return linprog(c,A_ub=D,b_ub=d,A_eq=E,b_eq=e,bounds=[(None,None)]*len(c),method='highs',
                   options={'dual_feasibility_tolerance':1e-8,'primal_feasibility_tolerance':1e-8})


# 函数功能：在实际 uy 固定的切片上自适应计算 ux/uz 可行域；每个投影顶点保留完整 WBC 可行见证。
def polygon(E,e,D,d,G,drift):
    # Project into (ux,uz) at the ACTUAL uy; all returned vertices carry a full
    # feasible WBC witness. Adapt edges until every support gap is <=1e-6.
    points=[];witness=[]
    # 函数功能：沿给定二维方向求可行域支持点，同时返回对应的完整 WBC 决策变量。
    def support(a):
        result=lp(-a@G[[0,2]],E,e,D,d)
        if not result.success:return None
        point=G[[0,2]]@result.x+drift[[0,2]]
        return point,result.x
    for theta in np.linspace(0,2*np.pi,16,endpoint=False):
        r=support(np.array([np.cos(theta),np.sin(theta)]))
        if r is None:return dict(points=[],empty=True)
        points.append(r[0]);witness.append(r[1])
    converged=False
    for _ in range(20):
        p=np.array(points);hull=ConvexHull(p);added=0
        for eq in hull.equations:
            a=eq[:2];r=support(a)
            if a@r[0]+eq[2]>1e-6:
                points.append(r[0]);witness.append(r[1]);added+=1
        if not added:converged=True;break
    hull=ConvexHull(points);ids=hull.vertices
    return dict(points=np.array(points)[ids].tolist(),witnesses=np.array(witness)[ids].tolist(),
                area=float(hull.volume),empty=False,support_converged=converged,tolerance=1e-6)


# 函数功能：读取快照和归档配置，筛选转身后的前进样本，复算逐平面残差与输入集合并导出所选摆动。
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);a=p.parse_args();root=a.directory
    task=(root/'gazebo_pilot.task.info').read_text()
    # 函数功能：从归档 task.info 读取唯一的指定数值配置，重复或缺失均触发断言。
    def setting(name):
        values=re.findall(r'^\s*'+re.escape(name)+r'\s+([+\-\d.eE]+)\b',task,re.M)
        assert len(values)==1,(name,values)
        return float(values[0])
    gain1=setting('safetyFilterHocbfGain1');gain2=setting('safetyFilterHocbfGain2')
    disturbance=setting('safetyFilterDisturbanceBound');sample_rate=setting('safetyFilterHocbfSampleRate');period=setting('safetyFilterMaxPeriod')
    samples=load(root/'wbc.jsonl');swings=load(root/'wbc.jsonl.swings.jsonl')
    assert samples and swings
    durations=np.array([s['end']-s['start'] for s in swings]);trot=durations[np.abs(durations-.4)<1e-4]
    assert len(trot)>0,'No emitted 0.4 s MPC swings'
    schedule=dict(n=len(durations),trot_n=len(trot),median_s=float(np.median(trot)),
        minimum_s=float(trot.min()),maximum_s=float(trot.max()),bins_ms=(np.arange(1,9)*np.median(trot)/8*1000).tolist())
    (root/'runtime_schedule.json').write_text(json.dumps(schedule,indent=2)+'\n')
    # Controller timestamps differ from ROS pose time. Map the forward-only
    # interval through the recorded per-tick ROS/controller timestamp pairs.
    trajectory=list(csv.DictReader((root/'gazebo_pilot.csv').open()))
    forward=[float(r['sim_time']) for r in trajectory if r['phase']=='forward']
    assert forward, 'No post-turn forward phase'
    ticks=list(csv.DictReader((root/'gazebo_pilot_wbc.csv').open()))
    ros=np.array([float(r['ros_time']) for r in ticks]);ct=np.array([float(r['sim_time']) for r in ticks])
    lo,hi=np.interp([min(forward),max(forward)],ros,ct)
    samples=[s for s in samples if lo<=s['time']<=hi]
    swings=[s for s in swings if lo<=s['start'] and s['end']<=hi]
    (root/'forward_selection.json').write_text(json.dumps(dict(controller_start=lo,controller_end=hi,ros_start=min(forward),ros_end=max(forward),samples=len(samples),swings=len(swings)),indent=2)+'\n')
    rows=[];plane_rows=[]
    for s in samples:
        q=vec(s,'q');J=arr(s,'J');u=(J@q[:J.shape[1]]+vec(s,'drift')).reshape(4,3)
        for leg in range(4):
            plane=arr(s,'planes_'+str(leg))
            if not plane.size:continue
            for j,r in enumerate(plane):
                normal=r[:3];h,hd=r[5:7];hold=[]
                for k in range(3):
                    t=period*k/2;tt=period**2 if k==2 else 0;gain=1+(gain1+gain2)*t+.5*gain1*gain2*tt
                    hold.append((gain1+gain2+gain1*gain2*t)*hd+gain1*gain2*h-gain*disturbance*np.linalg.norm(normal)-sample_rate*period-gain*normal@u[leg])
                plane_rows.append(dict(time=s['time'],leg=leg,plane=j,nx=r[0],ny=r[1],nz=r[2],offset=r[3],
                    h_raw=r[4],h_robust=h,psi1_robust=r[7],R_zero_hold=r[8]-normal@u[leg],R_hold=min(hold),
                    status=s['status_'+str(leg)],actuator_valid=s['actuator_valid']))
            relevant=plane_rows[-len(plane):]
            P=physical(s,leg)
            r_input=np.nan;r_eq=np.nan
            if P:
                E,e,D,d,G,drift=P;r_input=float(np.max(D@q-d));r_eq=float(np.max(np.abs(E@q-e)))
            rows.append(dict(time=s['time'],leg=leg,status=s['status_'+str(leg)],actuator_valid=s['actuator_valid'],
                h_min=min(r['h_robust'] for r in relevant),psi1_min=min(r['psi1_robust'] for r in relevant),
                R_min=min(r['R_hold'] for r in relevant),input_witness_ineq=r_input,input_witness_eq=r_eq,
                ux=u[leg,0],uy=u[leg,1],uz=u[leg,2],nominal_x=arr(s,'nominal')[0,leg],nominal_z=arr(s,'nominal')[2,leg],
                torque_usage=float(np.max(np.abs(q[-12:]))/12)))
    assert rows,'No HOCBF planes collected'
    write_csv(root/'hocbf_planes.csv',plane_rows);write_csv(root/'control_audit.csv',rows)
    # Select a complete forward swing that approaches an actual obstacle using
    # horizontal planned geometry, then favor model-valid rows over outcome.
    obstacles=[]
    scene=ET.parse(root/'gazebo_pilot.world.sdf').getroot().find('world')
    for model in scene.findall('model'):
        if model.get('name','').startswith('thin_obstacle'):
            centre=np.array(list(map(float,model.findtext('pose').split()))[:2])
            size=np.array(list(map(float,model.findtext('.//collision/geometry/box/size').split()))[:2])
            obstacles.append((centre,size/2+.019))
    candidates=[]
    for sw in swings:
        selected=[r for r in rows if r['leg']==sw['leg'] and sw['start']<=r['time']<=sw['end']]
        if not selected:continue
        score=sum(s['actuator_valid'] and bool(s['H']) and s['status_'+str(sw['leg'])] in [1,13,15,16] for s in samples if sw['start']<=s['time']<=sw['end'])
        leg=('LF','RF','LH','RH')[sw['leg']]
        footprint=np.array([[float(tick[f'{leg}_pd_{axis}']) for axis in 'xy']
                            for tick in ticks if sw['start']<=float(tick['sim_time'])<=sw['end']])
        if not len(footprint):continue
        distance=min(float(np.linalg.norm(np.maximum(np.abs(footprint-centre)-half,0),axis=1).min()) for centre,half in obstacles)
        candidates.append((distance,score,sw,selected))
    assert candidates,'No complete swing with active HOCBF diagnostic planes'
    geometry=lambda v:(round(v[0],9),-v[1],v[2]['start'])
    hocbf_distance,_,hocbf_swing,hocbf_rows=min(candidates,key=geometry)
    (root/'selected_hocbf_swing.json').write_text(json.dumps(dict(hocbf_swing,footprint_distance_m=hocbf_distance),indent=2)+'\n')
    write_csv(root/'selected_hocbf.csv',hocbf_rows)
    candidates=[v for v in candidates if v[1]>0]
    assert candidates,'No swing with actual model-valid hard safety rows'
    distance,_,sw,selected=min(candidates,key=geometry)
    sw=dict(sw,footprint_distance_m=distance)
    (root/'selected_swing.json').write_text(json.dumps(sw,indent=2)+'\n')
    write_csv(root/'selected_control.csv',selected)
    # Preserve all potential snapshot candidates and the deterministic rule.
    snapshot_candidates=[]
    for s in samples:
        leg=sw['leg']
        if sw['start']<=s['time']<=sw['end'] and s['actuator_valid'] and len(s['H']) and s['status_'+str(leg)] in [1,13,15,16]:
            snapshot_candidates.append(s)
    assert snapshot_candidates,'No physical model + safety constraint snapshot in selected swing'
    s=max(snapshot_candidates,key=lambda s:float(s['safety_projection']))
    E,e,D,d,G,drift=physical(s,sw['leg']);q=vec(s,'q');actual=G@q+drift
    # Fix uy, project ux/uz while allowing all admissible joint/force changes.
    E=np.vstack([E,G[1]]);e=np.r_[e,actual[1]-drift[1]]
    model=polygon(E,e,D,d,G,drift)
    H=arr(s,'H');hb=vec(s,'h');joint=polygon(E,e,np.vstack([D,H]),np.r_[d,hb],G,drift)
    snap=dict(time=s['time'],leg=sw['leg'],actual=actual.tolist(),nominal=arr(s,'nominal')[:,sw['leg']].tolist(),
        physical=model,joint=joint,selection='Full swing: Nearest horizontal distance to obstacle footprint, then most model-valid hard-safety samples; projected snapshots first, tie by time.',
        safety_projection=s['safety_projection'],E=E.tolist(),e=e.tolist(),D=D.tolist(),d=d.tolist(),H=H.tolist(),h=hb.tolist(),
        G=G.tolist(),drift=drift.tolist(),q=q.tolist())
    (root/'input_slice.json').write_text(json.dumps(snap,indent=2)+'\n')
    # True per-tick directional support bounds, not a constant ±80 acceleration box.
    bounds=[]
    for s in snapshot_candidates:
        E,e,D,d,G,drift=physical(s,sw['leg']);record=dict(time=s['time'])
        for axis in [0,2]:
            for sign in [-1,1]:
                res=lp(sign*G[axis],E,e,D,d)
                record[f'{"xz"[axis//2]}_{"max" if sign<0 else "min"}']=float(G[axis]@res.x+drift[axis]) if res.success else None
        bounds.append(record)
    write_csv(root/'input_bounds.csv',bounds)
    (root/'analysis_summary.json').write_text(json.dumps(dict(samples=len(samples),swings=len(swings),
        plane_samples=len(plane_rows),active_foot_samples=len(rows),actuator_valid=sum(r['actuator_valid'] for r in rows),
        h_negative=int(sum(r['h_min']<-1e-8 for r in rows)),psi_negative=int(sum(r['psi1_min']<-1e-8 for r in rows)),
        R_negative=int(sum(r['R_min']<-1e-8 for r in rows)),
        input_witness_violations=sum(r['input_witness_ineq']>1e-5 or r['input_witness_eq']>1e-5 for r in rows),
        selected_swing_start=sw['start'],selected_swing_end=sw['end']),indent=2)+'\n')
    print((root/'analysis_summary.json').read_text())

if __name__=='__main__':main()
